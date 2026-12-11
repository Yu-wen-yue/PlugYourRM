# custom/schemes/your_scheme/your_tracker.py
"""M3：选板 + 火控 + 会转的目标。

M2 打不了的东西有两类，都是"模型错了"，不是"参数没调好"：

    1. 小陀螺（底盘 8 rad/s）：一块板 0.15 s 里转过 70°，CV 直线外推会偏出
       1.8 m。改用"整机绕中心转"的模型，见 rig.py——多块板共享一个中心、
       一个转速，解出来就能解析预测。
    2. 前哨站：三块板绕塔心恒速转，几何上和"会转的整机"是同一件事，
       同一个模型直接吃。

除了预测，M3 还补了两件 M2 故意没做的事：

选板（`_select`）：
    不再是"离画面中心最近"，而是"正对自车 + 转角小 + 别来回换"。
    - 正对自车（板法线 · 中心→板 的方向）：法线越正对，单板 PnP 的深度
      越准（斜角是深度退化的根因），打起来也最稳。
    - 转角小：云台每帧都在为"上一块板"转，换板等于把这次的转角扔掉。
    - 锁定 + 迟滞：正在打的那块只要还正对、分数没差太多，就继续打它。

火控（`_fire_ok`）：
    开火不是"算出角度就按"，而是"云台**此刻真的**指在瞄准角上才按"——子弹是
    沿云台当时的朝向出膛的，云台还在追的时候开火，这一发注定打空。判据拿的是
    **未补偿的瞄准角** vs **云台实际角**，不是"补偿后指令 vs 外推后的云台"：
    后者两边加了同样的 τ·ω，会把"云台落后"一起抵消，门一开就开在云台还差
    1.5° 的时刻上（实测）。

    门限用**米**不用度：板半宽 67.5 mm，3.5 m 处是 1.1°、7 m 处只有 0.55°。
    写死角度等于远处放太宽、近处收太紧，所以按距离换算（`_FIRE_GATE_M`）。

多目标（MOT）：
    场景里不止一台车时，"选哪块板"就变成"选哪台车的哪块板"。分两级：
    - 先挑车：一台车的分数 = 它最好那块板的分数，车级也带迟滞（`_TARGET_SLACK`）。
      换车比换板贵——云台要甩更大角度，新车状态还可能没收敛。
    - 再挑板：M3 的规则（正对 + 转角小 + 锁定），只在选中的车里进行。
    同时给**每一台**确认过的整机都发预测点（`_build_predictions`）：一次 tick 返回
    多条 Prediction，按 robot / outpost / rune 分组，每条装下同一类型的所有板；
    center 只留给正在打的那台（渲染画成准星）。这样画面上能看到"还有谁"，
    而不只是"我在打谁"。

坐标：和 M2 一样，所有计算都在观测系（cfg.sim.frame，G 或 W）里做。
G 系的优点是"静止目标的位置恒定"——云台转不转都不影响；W 系就减 gimbal.pos。

写作指南：docs/writing_your_tracker.md
"""
from __future__ import annotations

import math
from typing import List, Optional, Tuple

import numpy as np

from config import cfg
from core.bus import debug_plot, public_bus
from core.bus.dataflow import Prediction, ShotSolution
from core.bus.messages import PublicMessages
from core.entities.property.entity_types import EntityType, TargetType
from core.interfaces.tracker import Tracker, register_tracker
from custom.components.traj_solvers.tjurm_traj_solver import TjurmTrajSolver
from custom.schemes.your_scheme.plate_tracker import PlateTrack, TrackBank
from custom.schemes.your_scheme.rig import Rig, RigBank

#: 前瞻量的上限：解算发散时别把云台甩到天上去
_MAX_LEAD_TIME = 0.6
#: 前馈角速度的限幅（rad/s）：指令跳变时别把云台甩飞
_MAX_RATE = 5.0
#: 前馈角速度的一阶低通系数（越大越信新的差分）
_RATE_ALPHA = 0.35
#: 开火门限：云台实际姿态与指令角的残差超过这个角就不开火（rad）
_FIRE_GATE = math.radians(0.5)
#: 开火门限的**物理**容差（米）。0.060 是板半宽 67.5 mm 的 0.9 倍；纵向取 0.055，
#: 因为纵向误差主要来自下坠补偿的模型误差（实测枪口与板心相差 1.29°，那本来就是
#: 补偿量本身），把门限收到板半高 27.5 mm 会把窗口关死。
#: 用米而不是度，是为了让门限随距离自动缩放：3.5 m 处 0.060 m = 0.98°，7 m 处 0.49°。
_FIRE_GATE_M = 0.060
_FIRE_GATE_V_M = 0.055
#: 伺服滞后补偿：云台速度环的响应延迟（s）。
#: 云台的角速度不是瞬间跟上的——实测速度内环的时间常数约 40 ms。指令只给
#: "此刻该指的角度"，云台就永远差一步（残差 ≈ 延迟 × 角速度，0.5 rad/s 的
#: 小陀螺上是 1° 多 = 3.5 m 处 7 cm，比半块板还宽）。把指令按"角速度 × 延迟"
#: 前推，云台转过这段延迟后正好落在瞄准点上。
#: 取 30 ms 而不是实测的 40 ms：从"看到这一帧"到"子弹真的出膛"还有状态快照
#: 的滞后（观测 50 Hz）与 fire_delay(20 ms)，那段时间云台也在转，会多前冲
#: 一点，两者相抵后 30 ms 实测最稳。
_SERVO_LEAD = 0.030
#: 观测与 tick 的时间差补偿（s）。观测 50 Hz、tick 300 Hz，同一帧观测会在
#: 0~20 ms 内的多个 tick 上被重复使用，而子弹是在**那个 tick 的时刻**出膛的。
#: 瞄准点按 `t_obs + 飞行时间` 算，就系统性早了平均 10 ms；8 rad/s 下这是
#: 0.33°（3.5 m 处 2 cm），正好是板半宽的 1/3。
_AIM_BIAS = 0.010
#: 开火还要求板"至少不是背对"（板法线 · 中心→板，余弦值）。
#: 取 0.3 而不是 0.05：掠射角上板在画面里只剩一条缝（投影宽度 = 13.5 cm ×
#: 余弦），打中概率极低，还会占掉一次冷却——宁可等它转正。
_FIRE_FACING = 0.3
#: 锁定保持的宽容度：正在打的板分数比最好的差不到这么多，就继续打它
_LOCK_SLACK = 0.12
#: 目标级（换车）的宽容度：正在打的那台车分数比最好的差不到这么多，就继续打它。
#: 换车比换板更贵——云台要甩过更大的角度，而且新车的状态可能还没收敛。
_TARGET_SLACK = 0.10
#: 车级选择：一台车"未来一个开火节拍里最差的可打性"，采样窗口与点数
_CAR_HORIZON = 0.20
_CAR_SAMPLES = 5


def _wrap_pi(angle: float) -> float:
    """把角度包到 [-π, π)。yaw 是圆周量，差分前必须先包。"""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


@register_tracker("yours")
class YourTracker(Tracker):
    description = "M3 自瞄：整机旋转模型 + 选板 + 到位才开火"

    #: 用弹道解算补偿重力下坠 + 提供飞行时间。置 False 就是纯几何瞄准（对照用）。
    use_ballistic = True
    #: 用速度前推瞄准点。置 False 就退化回 M1（打"刚才在哪"），用来对照。
    use_prediction = True
    #: 用整机旋转模型（rig.py）。置 False 就只剩 CV，打不了小陀螺（对照用）。
    use_rig = True
    #: 用火控判据（云台到位才开火）。置 False 就是 M2 的行为：算出角度就按。
    use_fire_control = True

    def __init__(self) -> None:
        self.frame = str(cfg.sim.frame).upper()
        self.ballistics = TjurmTrajSolver() if self.use_ballistic else None
        self.bank = TrackBank()
        self.rigs = RigBank()
        self._fire_delay = float(cfg.sim.bullet.fire_delay)
        self.lead_time = 0.0
        # 前馈角速度：靠连续两次指令角差分，再一阶低通
        self._last_ts: Optional[float] = None
        self._last_cmd: Optional[Tuple[float, float]] = None
        self._last_track = None
        self._locked = None
        self._target_rig = None
        self.target_count = 0
        self._yaw_rate = 0.0
        self._pitch_rate = 0.0

    def reset(self) -> None:
        self.bank.reset()
        self.rigs.reset()
        if self.ballistics is not None:
            self.ballistics.reset()
        self.lead_time = 0.0
        self._last_ts = None
        self._last_cmd = None
        self._last_track = None
        self._locked = None
        self._target_rig = None
        self.target_count = 0
        self._yaw_rate = 0.0
        self._pitch_rate = 0.0

    # ------------------------------------------------------------------ 入口
    def step(self, obs, self_state) -> List[Prediction]:
        if obs is None:
            return []
        if not obs.obs_armors:
            # 空帧（相机这一帧什么都没看到）不是"没事发生"，而是"该变老了"。
            # 早期版本在这里直接 return，结果 track 的 misses 永远是 0：
            # 目标一离开视野，它的 track 与整机就再也不会被淘汰，一直躺在
            # self.bank.tracks 里；等目标从别处回来，新观测还要跟这个"记忆里
            # 的旧位置"做关联，运气不好就把两个不同的东西接成一条。
            # 顺带把板级锁定清掉：看不见的板没什么好锁的。
            self.bank.step([], obs.timestamp)
            self.rigs.step([], obs.timestamp, self._ego_xy(self_state))
            self._locked = None
            return []

        # 1) 关联：每块板接到它自己的 track 上
        pairs = self.bank.step(obs.obs_armors, obs.timestamp)
        ego = self._ego_xy(self_state)
        # 2) 分组：哪几块板是同一台机器（同一中心 + 同一转速）
        rigs = (self.rigs.step(pairs, obs.timestamp, ego)
                if self.use_rig else [None] * len(pairs))
        # 3) 选板：正对自车 + 转角小 + 别来回换（_select 的说明在下面）
        picked = self._select(pairs, rigs, self_state, obs.timestamp)
        if picked is None:                     # 全是刚出现、还没确认的 track
            return []
        armor, track, rig = picked

        gimbal_pos = np.asarray(self_state.gimbal.pos, float)
        obs_point = np.asarray(armor.rel_pos, float)     # 观测系（cfg.sim.frame）
        facing = self._facing(obs_point, armor.rel_rpy, ego)

        # 4) 瞄准点前推到"子弹到达时刻"（会转的目标走整机旋转模型）
        aim, lead_time = self._aim_point(track, rig, obs.timestamp, obs_point, self_state)

        # 5) 角度：弹道解算优先（含下坠补偿），失败退回视线角
        los = self._line_of_sight(self._to_gimbal_frame(aim, gimbal_pos))
        solved = self._solve_angles(aim, self_state)
        if solved is not None:
            yaw, pitch_up = solved
        elif los is not None:
            yaw, pitch_up = los
        else:
            return []

        # 6) 角速度前馈：云台外环是纯 P，缺了它就有 ω/kp 的稳态滞后
        yaw_rate, pitch_rate = self._rates(obs.timestamp, track, rig, aim,
                                          gimbal_pos, obs.timestamp + lead_time)

        # 6.5) 伺服滞后补偿：速度环有 ~45 ms 延迟，指令若只给"此刻该指的角度"，
        #      云台就永远差一步（残差 ≈ 延迟 × 角速度）。按角速度前推，
        #      云台转过这段延迟后正好指在瞄准点上。
        yaw_cmd = _wrap_pi(yaw + _SERVO_LEAD * yaw_rate)
        pitch_cmd = pitch_up + _SERVO_LEAD * pitch_rate

        # 7) 火控：云台**现在**就指在瞄准角上，才允许出膛。
        #    注意比较的是未补偿的瞄准角 vs 云台实际角——不是"补偿后指令 vs
        #    外推后的云台"。后者两边都加了同样的 τ·ω，会把"云台落后"这件事
        #    一起抵消掉，于是门一开就开在"云台其实还差 1.5°"的时刻上。
        fire = self._fire_ok(yaw, pitch_up, self_state, facing, aim)

        # 8) 发 ShotSolution —— 云台唯一的驱动路径
        public_bus().publish(PublicMessages.CONTROL, ShotSolution(
            yaw=yaw_cmd,
            pitch=pitch_cmd,                   # 抬头为正，ControlManager 下发时取负
            yaw_rate=yaw_rate,                 # 前馈角速度，别让云台"追着跑"
            pitch_rate=pitch_rate,
            fire=fire,
            fire_mode="auto",
            timestamp=obs.timestamp,
        ))

        # MOT：给**每一台**确认过的整机都发预测点，而不只是正在打的那台。
        # 同一类型的多台车合在一条 Prediction 里（armors 是点列表，渲染会给每个点
        # 画一个标记）——这就是多目标的可视化。center 只给正在打的那台（大点 = 准星）。
        # 跨类型时 BusCache 每帧只渲染最后一条，所以正在打的那类必须最后发，
        # 见 `_build_predictions` 末尾的排序。
        preds = self._build_predictions(obs, pairs, rigs, armor, aim, lead_time)
        self.target_count = len(self.rigs.active(obs.timestamp)) if self.use_rig else 1

        # 曲线面板：obs_* 是当前视线角，pred_* 是指令角；差值是下坠补偿+提前量。
        # 注意 pitch 的符号：面板上 cmd/act 两条取自云台，而云台的 pitch 是
        # **低头为正**（`gimbal.world_rpy[1]`）。我们内部算的是抬头为正，
        # 这里取负号再发，四条曲线才在同一个坐标系里可比——否则品红会和
        # 橙绿上下颠倒，看着像控制反了。
        if los is not None:
            debug_plot(obs_yaw=los[0], obs_pitch=-los[1],
                       pred_yaw=yaw_cmd, pred_pitch=-pitch_cmd)
        self.lead_time = lead_time
        return preds

    # ------------------------------------------------------------------ 多目标输出
    def _build_predictions(self, obs, pairs, rigs, engaged_armor, aim,
                           lead_time) -> List[Prediction]:
        """把这一帧所有确认过的板都外推到命中时刻，按目标类型分成几条 Prediction。

        为什么要按类型分组：`PublicMessages.pred(target_type)` 只有 robot / outpost /
        rune 三个主题，渲染端的 BusCache 每个主题只留最新的一条。所以一条 Prediction
        必须装下**同一类型的所有目标**（armors 是点列表，渲染会给每个点画一个标记），
        而 center 只留给正在打的那台——它被画成准星，多画几个只会让人分不清在打谁。

        外推时刻用**正在打的那台**的前瞻时间，不是每台各算一次飞行时间：MOT 的显示
        语义是"子弹到达时这些板在哪"，而一次 tick 里没有必要为 8 块板各解一次弹道
        （这也是 300 Hz 下省下来的算力）。
        """
        t_impact = obs.timestamp + max(float(lead_time), 0.0)
        groups: dict = {}
        for (armor, trk), rig in zip(pairs, rigs):
            if not trk.confirmed:
                continue
            point = self._predict_point(trk, rig, obs.timestamp,
                                        np.asarray(armor.rel_pos, float), t_impact)
            if not np.all(np.isfinite(point)):
                continue
            tt = self._target_type(armor.entity_type)
            groups.setdefault(tt, []).append(np.asarray(point, float))

        engaged_type = (None if engaged_armor is None
                        else self._target_type(engaged_armor.entity_type))
        preds: List[Prediction] = []
        # 发布顺序有讲究：BusCache 每帧只把**最后一条** pred 交给渲染
        # （`_latest_preds[_last_pred_type]`），所以正在打的那类必须最后发，
        # 否则准星会被别的类型的预测挤掉。同一类型的所有目标在一条里，不受影响。
        for tt in sorted(groups, key=lambda k: k is engaged_type):
            preds.append(Prediction(
                target_type=tt,
                center=aim.copy() if tt is engaged_type else None,
                armors=groups[tt],
                timestamp=obs.timestamp,
                is_tracking=True,
            ))
        return preds

    # ------------------------------------------------------------------ 前推
    def _aim_point(self, track: PlateTrack, rig: Optional[Rig], t_obs: float,
                   obs_point: np.ndarray, self_state):
        """返回 (瞄准点, 前瞻时间)。前瞻时间 = fire_delay + 飞行时间。

        **不做不动点迭代**：M2 的匀速目标上迭代两三帧就收敛，但小陀螺上这是
        个陷阱——板在绕圈，飞行时间随板的位置变化，而 8 rad/s 下 100 ms 的
        时间差就是 0.8 rad 的相位差（0.16 m）。迭代会在两个"看起来都收敛"的
        解之间来回跳，指令每帧跳几十厘米，云台被甩得根本跟不上。
        所以只按**当前**观测点算一次飞行时间；板绕一圈的半径只有 0.2 m，
        飞行时间的变化不到 8 ms（相位 0.06 rad = 1.3 cm），忽略它换来的是
        一条平滑的指令曲线。
        """
        if not self.use_prediction or self.ballistics is None:
            return obs_point.copy(), 0.0

        solved = self.ballistics.solve_aim(obs_point, self_state)
        if solved is None:
            return obs_point.copy(), 0.0
        _yaw, _pitch, fly_time = solved
        # `_AIM_BIAS`：观测是 50 Hz 的，而 tick 是 300 Hz。同一帧观测会在 0~20 ms
        # 内的多个 tick 上被重复使用，而子弹是在**那个 tick 的时刻**出膛的。也就是说
        # 子弹真实的到达时刻是 `t_obs + Δ + 飞行时间`，而瞄准点算的是 `t_obs + 飞行时间`
        # ——系统性地早了 Δ（平均 10 ms）。8 rad/s 时 10 ms = 0.33°（3.5 m 处 2 cm），
        # 正好是板半宽的 1/3。给一个正的偏置把这半个观测周期补回来。
        lead = min(max(self._fire_delay + float(fly_time) + _AIM_BIAS, 0.0),
                   _MAX_LEAD_TIME)
        aim = self._predict_point(track, rig, t_obs, obs_point, t_obs + lead)
        if not np.all(np.isfinite(aim)):
            return obs_point.copy(), 0.0
        return aim, lead

    def _predict_point(self, track: PlateTrack, rig: Optional[Rig], t0: float,
                       obs_point: np.ndarray, t_future: float) -> np.ndarray:
        """板心在 t_future 的位置。

        会转的整机（|ω| 足够大）→ 绕中心转；否则 → CV 外推。
        旋转模型的输入用**本帧观测点**而不是滤波后的 track.pos：滤波器是为
        匀速目标设计的，对圆周运动会滞后一帧（8 rad/s 时 20 ms 就是 4 cm）。
        """
        if rig is not None and getattr(track, "rig", None) is rig and rig.spinning:
            return rig.plate_at(track, t_future)
        return track.position_at(t_future)

    def _solve_angles(self, aim, self_state) -> Optional[Tuple[float, float]]:
        """瞄准点 -> 云台 (yaw, 抬头为正的 pitch)。aim 必须在观测系（G 或 W）。"""
        if self.ballistics is None:
            return None
        solved = self.ballistics.solve_aim(aim, self_state)
        if solved is None:
            return None
        yaw, pitch_up, _fly_time = solved
        return float(yaw), float(pitch_up)

    # ------------------------------------------------------------------ 选板
    def _select(self, pairs, rigs, self_state,
                t: float) -> Optional[Tuple[object, PlateTrack, Optional[Rig]]]:
        """挑一块"最该打"的板。分两级：先挑**车**，再在车里挑**板**。

        M2 的规则是"离画面中心最近"，单看一帧没问题；但两块板挨着时，
        云台一转、画面中心一挪，"最近"就在两块板之间来回跳，指令每帧跳几十度，
        前馈被重置、云台被甩来甩去。

        M3 的分数 = 正对程度 - 0.55·(转角/π)：
            - 正对：板法线指着自车。斜角是单板 PnP 深度退化的根因，
              打正对的板，观测最准，也最符合"打脸"的物理直觉。
            - 转角：云台当前 yaw 到这块板的水平夹角。换板不是免费的。

        MOT 补的第一级（挑车）：两台车同时在画面里时，光按"板分"挑会在两台车之间
        来回跳（每台都有自己的正对板）。所以先把"一台车的最好板分"当成车的分数，
        车级也加迟滞（`_TARGET_SLACK`）——换车比换板贵得多，云台要甩过更大的角度，
        新车的状态也可能还没收敛。车分组用 `_group_key`：有整机用整机（同一台车的
        几块板算一个组），没有整机（刚出现、还没三角定位出来）就按单板算。

        最后是"锁定 + 迟滞"：正在打的板只要还正对、分数不比最好的差 `_LOCK_SLACK`，
        就继续打它。这一条把每帧的指令抖动压掉了。
        """
        ego = self._ego_xy(self_state)
        gimbal_yaw = float(self_state.gimbal.rpy[2])

        cands = []
        for (armor, trk), rig in zip(pairs, rigs):
            if not trk.confirmed:              # 一帧就开火等于拿噪声当目标
                continue
            p = np.asarray(armor.rel_pos, float)
            facing = self._facing(p, armor.rel_rpy, ego)
            dx, dy = float(p[0] - ego[0]), float(p[1] - ego[1])
            if abs(dx) < 1e-6 and abs(dy) < 1e-6:
                continue
            turn = abs(_wrap_pi(math.atan2(dy, dx) - gimbal_yaw))
            score = facing - 0.55 * min(turn / math.pi, 1.0)
            cands.append((score, facing, armor, trk, rig,
                          self._group_key(rig, trk)))

        if not cands:
            self._locked = None
            self._target_rig = None
            return None

        # 第一级：每台车取"它身上最正对的那块板" = 这台车的分数。
        # 车级**只看"正对"**，不看转角：转角取决于云台此刻指哪，而云台指哪又取决于
        # 选了谁——把它放进车级分数里会形成正反馈（选了 B，B 的转角就变小、分数
        # 更高，于是永远在 A/B 之间来回跳）。转角只在选定车之后用来挑板。
        per_target: dict = {}
        for key in {c[5] for c in cands}:
            per_target[key] = self._car_score(key, cands, t, ego)
        best_key = max(per_target, key=per_target.get)
        if self._target_rig is not None and self._target_rig in per_target:
            if per_target[self._target_rig] >= per_target[best_key] - _TARGET_SLACK:
                best_key = self._target_rig
        if best_key is not self._target_rig:
            self._locked = None            # 换车了，之前锁的板作废
        self._target_rig = best_key

        # 第二级：只在这台车的候选里挑，带锁定迟滞
        cands = [c for c in cands if c[5] is best_key]
        best = max(cands, key=lambda c: c[0])
        if self._locked is not None:
            for c in cands:
                if c[3] is self._locked:
                    if c[1] >= _FIRE_FACING and c[0] >= best[0] - _LOCK_SLACK:
                        best = c
                    break
            else:
                self._locked = None            # 旧板这一帧已经看不见了
        self._locked = best[3]
        return best[2], best[3], best[4]

    def _car_score(self, key, cands, t: float, ego) -> float:
        """一台车在未来一个开火节拍里"最差时刻"的可打性。

        分两步：
        1. 某一时刻的可打性 = 这台车**所有已知板**里最正对的那块的 facing。
           不能只看"这一帧看到的板"：小陀螺转到两块板中间时，可见的那块是斜的
           （facing ≈ 0.2），而正对自车的那块看不见（facing ≈ 1）。
        2. 再对 `_CAR_HORIZON` 内的几个时刻取**最小值**（最坏时刻）。

        第二点是必须的，而且靠第 1 步的"瞬时最大值"还不够：四板车转起来时，
        它的最大 facing 在 0.707（两块板正中间）到 1.0（某块正对）之间以
        4 倍转速振荡（8 rad/s → 5 Hz），而旁边一辆静止车的 facing 是常数 0.97。
        谁大谁小取决于旋转相位，于是车级选择以 5 Hz 在两台车之间来回翻——
        实测 8 s 换了 50 次车、只打出 6 发子弹。取窗口内最小值，旋转车的分数
        被压到 0.707 这个**与相位无关的下界**，比较就稳定了：
        它衡量的是"这台车在一整个开火节拍里是否一直有板可打"。

        没有整机模型的候选（单板、刚出现）只能用观测里的 facing。
        """
        own = [c for c in cands if c[5] is key]
        fallback = max((c[1] for c in own), default=-1.0)
        if not isinstance(key, Rig):
            return fallback
        plates = [trk for trk in self.bank.tracks
                  if getattr(trk, "rig", None) is key and trk.confirmed]
        if not plates:
            return fallback
        worst = 1.0
        for i in range(_CAR_SAMPLES):
            ti = t + _CAR_HORIZON * i / float(_CAR_SAMPLES - 1)
            worst = min(worst, max(key.facing_at(trk, ti, ego) for trk in plates))
        return worst

    @staticmethod
    def _group_key(rig: Optional[Rig], track: PlateTrack):
        """候选的"组"键：有整机就用整机（同一台车的板算一组），没有就按单板。

        这一帧没分组成功的板（`_attach` 的角度容差没过）如果**以前**绑过某台整机，
        仍按那台整机分组：否则同一台车会因为"这一帧没挂上"而产生第二个组，
        选车时在两者之间来回跳。

        用对象身份而不是 id()：同一个 Rig 对象在一帧里是唯一的那一台车，
        被 `_prune` 掉之后重新建的那台是新对象，也就自动是新的组（这是对的：
        我们本来就没法声称"刚丢了一秒又出现的那个还是同一台"）。
        """
        if rig is not None:
            return rig
        bound = getattr(track, "rig", None)
        return bound if bound is not None else track

    # ------------------------------------------------------------------ 火控
    def _fire_ok(self, yaw: float, pitch_up: float, self_state,
                 facing: float, aim=None) -> bool:
        """开火判据：云台**此刻的实际朝向**与瞄准角之差在 0.5° 内。

        为什么看**实际云台**而不是"指令算出来就按"：子弹是沿云台**当时**的朝向
        出膛的。云台还在追（换板、刚起步、或者在跟小陀螺）的时候开火，出膛方向
        就是错的——这一发注定打空，还会让曲线面板看起来像"预测错了"。

        yaw / pitch_up 传的是**未补偿的瞄准角**（不含 `_SERVO_LEAD`）。曾经的写法
        是"补偿后指令 vs 按 τ 外推的云台姿态"，那是自我欺骗：等式两边都加了
        同样的 τ·ω，云台落后的量被一起抵消了。实测（`_m5_fireprobe.py`，8 rad/s）
        发现按老判据开火时，枪口指向与最近真值板的夹角中位数就有 **1.47°**
        （3.5 m 处 9 cm，比半块板还宽），而判据自己认为残差 < 0.5°。改成"实际
        云台 vs 瞄准角"之后，门限量的就是真正的落点误差。

        曾经加过一条"命中时刻板要正对自车"的判据，是错的：板是一块实心平面，
        子弹只要在那一刻到达板心就必然穿过它，斜着进也一样（BulletManager 用
        线段与板的矩形求交，不看入射角）。真正决定能不能中的是**到达时刻的
        位置**，而这已经由 ψ 外推 + 角速度前馈保证了。那条判据把开火窗口砍掉
        一半以上，纯属自残。
        """
        if not self.use_fire_control:
            return True
        if facing < _FIRE_FACING:
            return False
        gimbal = self_state.gimbal
        # 门限用**米**而不是度：板的物理半宽是 67.5 mm，3.5 m 处等于 1.1°、7 m 处
        # 只有 0.55°。写死角度会在远处放得太宽（打边缘）、近处收得太紧（白等）。
        dist = None
        if aim is not None:
            try:
                dist = float(np.hypot(float(aim[0]), float(aim[1])))
            except Exception:
                dist = None
        if dist is not None and dist > 0.3:
            gate_yaw = math.atan2(_FIRE_GATE_M, dist)
            gate_pitch = math.atan2(_FIRE_GATE_V_M, dist)
        else:                                  # 拿不到距离就退回固定门限
            gate_yaw = gate_pitch = _FIRE_GATE
        # gimbal.rpy[1] 是"低头为正"，瞄准角是"抬头为正"，所以这里是加号
        if abs(_wrap_pi(yaw - float(gimbal.rpy[2]))) > gate_yaw:
            return False
        if abs(pitch_up + float(gimbal.rpy[1])) > gate_pitch:
            return False
        return True

    # ------------------------------------------------------------------ 前馈
    def _rates(self, t: float, track, rig, aim, gimbal_pos,
               t_impact: float) -> Tuple[float, float]:
        """指令角的角速度（rad/s），喂给云台外环当前馈。

        有整机模型时**解析求**：板的速度 = 中心平移 + ω×r，再投影成云台的
        角度变化率。差分只在退路（没有 rig 的匀速目标）上用——指令角本身有
        噪声，差分再平滑出来的 ω 总是偏小，而外环纯 P 的稳态滞后就是 ω/kp，
        8 rad/s 的板在 3.5 m 处差 3° 就是 0.18 m，板才 0.135 m 宽。
        """
        d = self._to_gimbal_frame(aim, gimbal_pos)
        if rig is not None and getattr(track, "rig", None) is rig and rig.spinning:
            v = rig.plate_vel(track, t_impact)
            h2 = float(d[0] ** 2 + d[1] ** 2)
            if h2 > 1e-9:
                yaw_rate = (d[0] * v[1] - d[1] * v[0]) / h2
                h = math.sqrt(h2)
                d2 = h2 + float(d[2] ** 2)
                v_h = (d[0] * v[0] + d[1] * v[1]) / h
                pitch_rate = (h * v[2] - d[2] * v_h) / max(d2, 1e-9)
                return (float(np.clip(yaw_rate, -_MAX_RATE, _MAX_RATE)),
                        float(np.clip(pitch_rate, -_MAX_RATE, _MAX_RATE)))

        # 退路：差分（只在"新的一帧观测"上做，300 Hz 的重复 tick 差分会得到 0）
        yaw, pitch_up = self._line_of_sight(d) or (0.0, 0.0)
        t = float(t)
        if track is not self._last_track:
            self._last_track = track
            self._last_ts = None
            self._last_cmd = None
            self._yaw_rate = 0.0
            self._pitch_rate = 0.0
        yaw, pitch_up = self._line_of_sight(d) or (0.0, 0.0)
        if self._last_ts is not None and self._last_cmd is not None:
            dt = t - self._last_ts
            if 1e-6 < dt < 0.5:
                dyaw = _wrap_pi(yaw - self._last_cmd[0]) / dt
                dpitch = (pitch_up - self._last_cmd[1]) / dt
                self._yaw_rate = (_RATE_ALPHA * dyaw
                                  + (1.0 - _RATE_ALPHA) * self._yaw_rate)
                self._pitch_rate = (_RATE_ALPHA * dpitch
                                    + (1.0 - _RATE_ALPHA) * self._pitch_rate)
        self._last_ts = t
        self._last_cmd = (float(yaw), float(pitch_up))
        return (float(np.clip(self._yaw_rate, -_MAX_RATE, _MAX_RATE)),
                float(np.clip(self._pitch_rate, -_MAX_RATE, _MAX_RATE)))

    # ------------------------------------------------------------------ 几何
    def _ego_xy(self, self_state) -> np.ndarray:
        """自车（云台中心）在观测系里的位置：G 系就是原点。"""
        if self.frame == "W":
            return np.asarray(self_state.gimbal.pos, float)[:2]
        return np.zeros(2)

    def _facing(self, point, rel_rpy, ego) -> float:
        """板有多"正对"自车：板法线 · (自车→板) 方向的余弦，[-1, 1]。

        板的法线在水平面内是 [cos ψ, sin ψ]（ψ = rel_rpy[2]，绝对系 yaw），
        也就是这块板相对整机中心的方向。所以"正对自车"就是"这块板的法线
        指回自车"，和整机模型用的是同一个几何。
        """
        p = np.asarray(point, float)
        psi = float(np.asarray(rel_rpy, float)[2])
        dx, dy = float(ego[0] - p[0]), float(ego[1] - p[1])
        norm = math.hypot(dx, dy)
        if norm < 1e-6:
            return 0.0
        return float((math.cos(psi) * dx + math.sin(psi) * dy) / norm)

    def _to_gimbal_frame(self, point, gimbal_pos) -> np.ndarray:
        """观测系的点 -> G 系（相对云台中心）。W 系才需要平移。"""
        p = np.asarray(point, float)
        if self.frame == "W":
            return p - gimbal_pos
        return p

    @staticmethod
    def _line_of_sight(aim) -> Optional[Tuple[float, float]]:
        """G 系瞄准点 -> 视线 (yaw, 抬头为正的 pitch)；正下方无解。"""
        dx, dy, dz = (float(v) for v in aim)
        horiz = math.hypot(dx, dy)
        if horiz < 1e-6:
            return None
        return math.atan2(dy, dx), math.atan2(dz, horiz)

    # ------------------------------------------------------------------ 分类
    @staticmethod
    def _target_type(entity_type) -> TargetType:
        et = EntityType.coerce(entity_type)
        if et is EntityType.Rune:
            return TargetType.RUNE
        if et is EntityType.Outpost:
            return TargetType.OUTPOST
        return TargetType.ROBOT
