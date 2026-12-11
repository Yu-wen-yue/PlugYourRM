# custom/schemes/your_scheme/rig.py
"""M3：整机模型（rig）——多块板共享一个中心、一个转速。

为什么 M2 的 CV 模型打不了小陀螺：

    底盘 8 rad/s 时，一块板 0.15 s（= 子弹飞行时间）里转过 1.2 rad。
    CV 模型沿切线直线外推，横向误差 ≈ (ω·dt)²/2 · r ≈ 1.8 m —— 不是调参能救的，
    是模型错了。

但物理上有更强的约束可用：同一个机器人的所有板，绕**同一个中心**以**同一个
角速度**转：

    p_i(t) = c(t) + R_z(ω·t) · (p_i(0) - c(0))

估出 c 和 ω，任意未来时刻的板心都是解析解，不需要模型去猜加速度。

c 从哪来：
    每块板给出的约束是 "板在中心外侧 r 处，且法线沿 u_i"：
        c = p_i - r_i · u_i,    u_i = [cos ψ_i, sin ψ_i]
    （ψ_i 是板在绝对系的 yaw，也就是它相对中心的方向——见 chassis.py /
      outpost.py 里 `world_rpy[2] = yaw + 该板的安装角`）
    两条射线求交就是一个 2x2 线性方程组，**顺手把 r 也解出来了**，
    所以不需要预先知道这是英雄（0.25 m）还是前哨站（0.275 m）。

ω 从哪来：
    同一块板相邻两帧的 ψ 差 / dt。同一块板 = 同一条 track，ψ 的差就是整机的
    转速，不需要知道它是第几块板。

这个模型的另一个好处：静/慢速目标时 ω≈0，公式退化成"中心不动、板不动"，
和 CV 走的是同一条路，不会因为"引入了旋转模型"而变差。

多目标（MOT）：
    每台 Rig 带一个只增不复用的 track_id，由 `_resolve` 在"中心最近"的框架下维持；
    一帧之内一台机器只能被一个板组认领（`used` 集合），否则挨得近的两台车会被并成
    一台——这是多目标里最典型的身份错误。`RigBank.active(t)` 给出当前所有已确认的
    整机，Tracker 用它给**每一台**都发预测点，而不只是正在打的那一台。
    身份是**自己造的**：Observation 不带身份，这里不假装能认出"这是 3 号步兵"，
    只保证"和上一帧那个中心是同一台"。
"""
from __future__ import annotations

import itertools
import math
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from core.algorithms.filters.kalman import KalmanFilter
from core.entities.property.entity_types import EntityType

__all__ = ["Rig", "RigBank", "center_from_pair", "wrap_pi"]

#: 整机身份号：只递增、不复用。它只用于调试与统计（"这还是上一帧那台机器吗"），
#: 不参与任何几何计算——Observation 本来就没有身份，身份是我们自己造的。
_next_track_id = itertools.count(1)

#: 板心到整机中心的物理半径范围（0.2 / 0.25 是车，0.275 是前哨站）
_RADIUS_MIN = 0.06
_RADIUS_MAX = 0.80
#: 两块板的法线太接近平行时，射线求交是病态的
_PARALLEL_SIN = 0.30
#: 两块板的半径差太大，就不是同一台机器（0.25 与 0.2 之间还留了 5 cm 余量）
_RADIUS_SPREAD = 0.15
#: 新的中心估计离已有 rig 多近才算同一台
_MERGE_GATE = 0.55
#: 单块板挂靠已有 rig 时，法线与"中心→板"方向的夹角容差
_ANGLE_TOL = 0.40
#: 转速上限（rad/s）
_MAX_OMEGA = 14.0
#: 相位量测噪声（rad）：板正对时约 0.06 rad；斜着了按 1/facing 放大
_PHASE_SIGMA = 0.06
#: 板太斜时它的位置基本不可信，直接把量测丢掉
_PHASE_MIN_FACING = 0.35
#: 相位创新门限（rad）：超过它说明量测和预测差了半圈以上，按"串板"处理
_PHASE_SWAP_GATE = 0.6
#: 相位滤波器的角加速度噪声（rad/s²）。小陀螺的转速是**几乎恒定**的，
#: 这个值给大了（比如 25）滤波器会一直"以为转速随时会变"，σ_ω 卡在 3 rad/s
#: 下不来，θ 的斜率就全被噪声带偏——实测 θ 只走到真值的一半。
_SIGMA_OMEGA_ACC = 0.8
#: 转速的先验标准差（rad/s）
_OMEGA_PRIOR = 6.0
#: 低于这个转速就不值得走旋转模型（CV 已经够准）
_MIN_OMEGA = 0.8
#: 多久没见到就丢掉这个 rig（秒）
_MAX_IDLE = 1.2

#: 中心滤波器的量测噪声：三角定位单帧误差 mean 4 cm / p90 10 cm / max 15 cm，
#: 按 12 cm 设定才能把逐帧抖动（10–15 cm）平均掉，否则瞄准点会跟着抖。
_R_CENTER = np.eye(2) * (0.12 ** 2)
#: 中心滤波器的观测矩阵：只看位置
_H_CENTER = np.zeros((2, 4))
_H_CENTER[0, 0] = _H_CENTER[1, 1] = 1.0
#: 中心的加速度噪声（前哨站/小陀螺基本原地转，中心几乎不动；平移目标也远小于 3 m/s²）
_SIGMA_CENTER_ACC = 0.5


def wrap_pi(angle: float) -> float:
    """把角度包到 [-π, π)。"""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def _unit(psi: float) -> np.ndarray:
    """板的法线（水平面内），也就是"板相对整机中心"的方向。"""
    return np.array([math.cos(psi), math.sin(psi)])


def _F_center(dt: float) -> np.ndarray:
    f = np.eye(4)
    f[0, 2] = f[1, 3] = dt
    return f


def _Q_center(dt: float) -> np.ndarray:
    q = _SIGMA_CENTER_ACC * _SIGMA_CENTER_ACC
    Q = np.zeros((4, 4))
    d3, d2 = dt ** 3 / 3.0, dt ** 2 / 2.0
    for i in range(2):
        Q[i, i] = q * d3
        Q[i, i + 2] = Q[i + 2, i] = q * d2
        Q[i + 2, i + 2] = q * dt
    return Q


def center_from_pair(p_i, psi_i: float, p_j, psi_j: float) -> Optional[np.ndarray]:
    """两板射线求交，解出整机中心（xy）。

    约束 c = p - r·u，两块板联立：
        r_i·u_i - r_j·u_j = p_i - p_j
    解出 (r_i, r_j) 后 c = p_i - r_i·u_i。

    返回 None 表示这组解不成立（两板近乎平行 / 半径不可能 / 两板半径差太大），
    调用方应当"不信"这次配对——宁可不分组，也不要分错组。
    """
    u_i, u_j = _unit(psi_i), _unit(psi_j)
    A = np.array([[u_i[0], -u_j[0]], [u_i[1], -u_j[1]]])
    if abs(float(np.linalg.det(A))) < _PARALLEL_SIN:
        return None
    b = np.asarray(p_i, float)[:2] - np.asarray(p_j, float)[:2]
    try:
        r_i, r_j = np.linalg.solve(A, b)
    except np.linalg.LinAlgError:
        return None
    if not (_RADIUS_MIN < r_i < _RADIUS_MAX):
        return None
    if not (_RADIUS_MIN < r_j < _RADIUS_MAX):
        return None
    if abs(float(r_i) - float(r_j)) > _RADIUS_SPREAD:
        return None
    return np.asarray(p_i, float)[:2] - float(r_i) * u_i


class Rig:
    """一台整机：中心（CV 滤波器）+ 转角相位 / 转速。

    两条状态互相独立：
      * 中心 [cx, cy, vx, vy]：只管平移；
      * 相位 [θ, ω]：只管绕中心转。
    任意一块板的未来位置 = c(t) + r·[cos(θ+off), sin(θ+off)]，
    其中 off 是这块板相对整机相位的固定安装角。

    为什么要把"转角"单独当成状态：一块板只有在**正对**相机的那小半段时间里
    位置才准，斜着的时候单板 PnP 的深度误差能到 0.2 m（实测）。整机模型的好处
    是——斜着的那几帧可以不看，等它转回来；而且哪块板测到的 θ 都是同一个 θ，
    一块板转出视野、另一块板转进来，θ 不会断。
    """

    def __init__(self, entity_type, center_xy, t: float) -> None:
        x0 = np.array([float(center_xy[0]), float(center_xy[1]), 0.0, 0.0])
        self.kf = KalmanFilter(x0=x0, P0=np.diag([1e-2, 1e-2, 1.0, 1.0]))
        # 相位：初始完全不确定（π²），第一次量测直接把它拉到实测值
        self.phase_kf = KalmanFilter(
            x0=np.array([0.0, 0.0]),
            P0=np.diag([math.pi ** 2, _OMEGA_PRIOR ** 2]),
        )
        self.entity_type = entity_type
        #: 整机身份号（MOT 用）：同一台机器跨帧不变，被 _prune 掉就永久消失
        self.track_id = next(_next_track_id)
        self.t = float(t)
        self.t_phase = float(t)
        self.born = float(t)
        self.last_seen = float(t)
        self.updates = 0
        self.phase_updates = 0

    # ---------------------------------------------------------- 中心
    @property
    def center(self) -> np.ndarray:
        return self.kf.x[:2].copy()

    @property
    def vel(self) -> np.ndarray:
        return self.kf.x[2:].copy()

    def predict_to(self, t: float) -> None:
        dt = float(t) - self.t
        if dt > 1e-9:
            self.kf.predict(_F_center(dt), _Q_center(dt))
            self.t = float(t)

    def center_at(self, t: float) -> np.ndarray:
        dt = float(t) - self.t
        return self.kf.x[:2] + self.kf.x[2:] * dt

    def push_center(self, meas, t: float) -> None:
        self.predict_to(t)
        self.kf.update(np.asarray(meas, float).reshape(2), _H_CENTER, _R_CENTER)
        self.updates += 1
        self.last_seen = float(t)

    # ---------------------------------------------------------- 相位
    @property
    def phase(self) -> float:
        return float(self.phase_kf.x[0])

    @property
    def omega(self) -> float:
        return float(self.phase_kf.x[1]) if self.phase_updates else 0.0

    @property
    def spinning(self) -> bool:
        return abs(self.omega) >= _MIN_OMEGA

    @property
    def confirmed(self) -> bool:
        """中心被量测过至少 3 次，才当成"确实存在的一台机器"。

        一帧就给它发预测，等于把三角定位的噪声当成目标；MOT 的候选集只收确认过的。
        """
        return self.updates >= 3

    def _predict_phase(self, t: float) -> None:
        dt = float(t) - self.t_phase
        if dt > 1e-9:
            F = np.array([[1.0, dt], [0.0, 1.0]])
            q = _SIGMA_OMEGA_ACC ** 2
            Q = np.array([[q * dt ** 3 / 3.0, q * dt ** 2 / 2.0],
                          [q * dt ** 2 / 2.0, q * dt]])
            self.phase_kf.predict(F, Q)
            self.t_phase = float(t)

    def phase_at(self, t: float) -> float:
        dt = float(t) - self.t_phase
        return float(self.phase_kf.x[0] + self.phase_kf.x[1] * dt)

    def observe_phase(self, theta_meas: float, t: float, sigma: float) -> None:
        """θ 是绕圈量：先把量测搬到预测值附近，再喂线性 KF。"""
        self._predict_phase(t)
        pred = float(self.phase_kf.x[0])
        z = pred + wrap_pi(float(theta_meas) - pred)
        self.phase_kf.update(np.array([z]),
                             np.array([[1.0, 0.0]]),
                             np.array([[float(sigma) ** 2]]))
        # 转速限幅在滤波之后：物理上不存在 14 rad/s 以上的底盘
        self.phase_kf.x[1] = float(np.clip(self.phase_kf.x[1], -_MAX_OMEGA, _MAX_OMEGA))
        self.phase_updates += 1
        self.last_seen = float(t)

    def set_phase(self, theta: float, t: float) -> None:
        self._predict_phase(t)
        self.phase_kf.x[0] = float(theta)

    # ---------------------------------------------------------- 预测
    def _sources(self, trk, t: float) -> list:
        """这块板在 t 时刻的方位角候选 [(角度, 方差), ...]。

        两个估计源，物理上是同一个角（板法线方向 == 它相对中心的径向方向）：
        - 整机共享相位：跨板连续，样本多；换板不重建，但吃三角化中心的噪声。
        - 板自己的 ψ 滤波：PnP 直出，板正对时极准；但跟踪的板一换就从零开始学 ω。
        8 rad/s 下实测：共享相位 3.1°、单板 13.9° —— 单板输在"每 0.4 s 重建一次"，
        不是输在准度。所以按方差投票，别写死优先级。
        """
        out = []
        if self.phase_updates >= 4 and getattr(trk, "rig", None) is self:
            dt = float(t) - self.t_phase
            p = self.phase_kf.P
            var = float(p[0, 0] + 2.0 * dt * p[0, 1] + dt * dt * p[1, 1])
            off = float(getattr(trk, "rig_off", 0.0))
            out.append((self.phase_at(t) + off, max(var, 0.0)))
        kf = getattr(trk, "psi_kf", None)
        if kf is not None:
            dt = float(t) - float(getattr(trk, "t_psi", t))
            p = kf.P
            var = float(p[0, 0] + 2.0 * dt * p[0, 1] + dt * dt * p[1, 1])
            out.append((float(kf.x[0]) + float(kf.x[1]) * dt, max(var, 0.0)))
        return out

    def _plate_angle(self, trk, t: float) -> float:
        best = None
        for ang, var in self._sources(trk, t):
            if best is None or var < best[1]:
                best = (ang, var)
        if best is not None:
            return best[0]
        return self.phase_at(t) + float(getattr(trk, "rig_off", 0.0))

    def _plate_rate(self, trk) -> float:
        """这块板此刻的角速度（rad/s）。

        所有板绕同一根轴转，共享相位的 ω 是把所有板的观测汇在一起学的，
        比单板 ψ 滤波的 ω 稳；单板只有在跟踪刚开始（还没攒够样本）时才有优势。
        """
        bound = getattr(trk, "rig", None) is self
        if bound and self.phase_updates >= 10:
            return self.omega
        w = getattr(trk, "omega_psi", None)
        return self.omega if w is None else float(w)

    def plate_at(self, trk, t_future: float) -> np.ndarray:
        """这块板在 t_future 的中心位置：中心平移 + 绕中心转过 θ。"""
        c = self.center_at(t_future)
        a = self._plate_angle(trk, t_future)
        r = float(getattr(trk, "rig_r", 0.2))
        z = float(getattr(trk, "rig_z", 0.0))
        return np.array([c[0] + r * math.cos(a), c[1] + r * math.sin(a), z])

    def plate_vel(self, trk, t_future: float) -> np.ndarray:
        """板心在 t_future 的速度（观测系）：中心平移 + 绕中心的切向速度。

        云台的角速度前馈就该用它算，不要去差分指令角——指令角本身带噪声，
        差分再平滑出来的 ω 总是偏小，而云台外环是纯 P，前馈差一点就是
        几度的稳态滞后（8 rad/s 的板在 3.5 m 处，3° 就是 0.18 m，板才 0.135 m 宽）。
        """
        a = self._plate_angle(trk, t_future)
        r = float(getattr(trk, "rig_r", 0.2))
        w = self._plate_rate(trk)
        vx, vy = self.vel
        return np.array([vx - w * r * math.sin(a),
                         vy + w * r * math.cos(a),
                         0.0])

    def facing_at(self, trk, t_future: float, ego_xy) -> float:
        """t_future 时刻这块板有多"正对"自车（1 = 正对，<=0 = 背对）。"""
        p = self.plate_at(trk, t_future)[:2]
        a = self._plate_angle(trk, t_future)
        v = np.asarray(ego_xy, float)[:2] - p
        n = float(np.linalg.norm(v))
        if n < 1e-6:
            return 0.0
        return float((math.cos(a) * v[0] + math.sin(a) * v[1]) / n)

    def predict_plate(self, plate_pos, t_now: float, t_future: float) -> np.ndarray:
        """无绑定时期的兜底预测：绕当前中心转 ω·dt（保留给 _attach 的单板路径）。"""
        p = np.asarray(plate_pos, float)
        dt = float(t_future) - float(t_now)
        c = self.center_at(t_now)
        off = p[:2] - c
        ang = self.omega * dt
        ca, sa = math.cos(ang), math.sin(ang)
        rot = np.array([ca * off[0] - sa * off[1], sa * off[0] + ca * off[1]])
        c_f = c + self.vel * dt
        return np.array([c_f[0] + rot[0], c_f[1] + rot[1], p[2]])


class RigBank:
    """把"这一帧看到的板"分成几台整机，并维护每台的中心与转速。

    分组的唯一依据是几何：两块板要是能由同一个中心 + 各自的半径解释，
    它们就是同一台。这里不猜"身份"（Observation 本来也没有身份）。
    """

    def __init__(self, *, max_idle: float = _MAX_IDLE) -> None:
        self.max_idle = float(max_idle)
        self.rigs: List[Rig] = []
        self._last_t: Optional[float] = None
        self._last_out: List[Optional[Rig]] = []

    def reset(self) -> None:
        self.rigs.clear()
        self._last_t = None
        self._last_out = []

    # ------------------------------------------------------------------ 入口
    def step(self, pairs, t: float, ego_xy=None) -> List[Optional[Rig]]:
        """pairs = [(armor, track), ...]，返回与之一一对应的 rig（或 None）。

        ego_xy 是自车在观测系里的位置：G 系原点就是自车，传 None 即可；
        W 系必须传 gimbal.pos。它只用来判断"这块板现在有多正对"，
        也就是这次位置量测值不值得信。
        """
        t = float(t)
        # 与 TrackBank.step 同理：时间轴倒退（R 复位）时不能拿旧水位去重，
        # 否则复位后要等 sim 时间重新追上旧时间戳，跟踪才会有反应。
        if self._last_t is not None and t < self._last_t - 1e-6:
            self._last_t = None
            self._last_out = []
        if self._last_t is not None and t <= self._last_t + 1e-9:
            return self._last_out
        ego = np.zeros(2) if ego_xy is None else np.asarray(ego_xy, float)[:2]

        items: List[Optional[Tuple[EntityType, np.ndarray, float, object]]] = []
        for armor, trk in pairs:
            et = EntityType.coerce(armor.entity_type)
            if et is EntityType.Rune or getattr(armor, "rel_rpy", None) is None:
                items.append(None)
                continue
            psi = float(np.asarray(armor.rel_rpy, float)[2])
            items.append((et, np.asarray(armor.rel_pos, float), psi, trk))

        groups = self._group(items, t)
        out: List[Optional[Rig]] = [None] * len(items)
        # 一帧之内一台机器只能对应一个板组：两个板组同时抢到同一个 rig，
        # 就是把两台车并成了一台（多目标时这是最典型的身份错误）。
        used: set = set()
        for members, center in groups:
            rig = self._resolve(members, items, center, t, used)
            if rig is None:
                continue
            used.add(rig.track_id)
            for idx in members:
                out[idx] = rig
                self._bind_plate(rig, items[idx], t, ego)

        # 单块板：挂靠到已经知道中心的 rig 上（只在几何说得通时）
        for idx, item in enumerate(items):
            if item is None or out[idx] is not None:
                continue
            rig = self._attach(item, t)
            if rig is not None:
                out[idx] = rig
                self._bind_plate(rig, item, t, ego)

        self._prune(t)
        self._last_t = t
        self._last_out = out
        return out

    # ------------------------------------------------------------------ 分组
    def _group(self, items, t: float):
        """两两求中心；能配对的板并成一组，取中心估计的中位数。"""
        n = len(items)
        parent = list(range(n))

        def find(a: int) -> int:
            while parent[a] != a:
                parent[a] = parent[parent[a]]
                a = parent[a]
            return a

        def union(a: int, b: int) -> None:
            ra, rb = find(a), find(b)
            if ra != rb:
                parent[rb] = ra

        cand: List[Tuple[int, int, np.ndarray]] = []
        for i in range(n):
            if items[i] is None:
                continue
            for j in range(i + 1, n):
                if items[j] is None or items[i][0] is not items[j][0]:
                    continue
                c = center_from_pair(items[i][1], items[i][2],
                                     items[j][1], items[j][2])
                if c is None:
                    continue
                union(i, j)
                cand.append((i, j, c))

        buckets: Dict[int, List[int]] = {}
        for idx in range(n):
            if items[idx] is None:
                continue
            buckets.setdefault(find(idx), []).append(idx)

        groups = []
        for members in buckets.values():
            if len(members) < 2:
                continue
            centers = [c for (i, j, c) in cand
                       if i in members and j in members]
            if not centers:
                continue
            groups.append((members, np.median(np.array(centers), axis=0)))
        return groups

    def _resolve(self, members, items, center, t: float,
                 used: Optional[set] = None) -> Optional[Rig]:
        """把一组板对上一个 rig：优先复用附近已有的，没有就新建。

        `used` 是本帧已经被别的板组占掉的 track_id。跳过它们，否则两台车挨得近时
        会先后落到同一个 rig 上，身份当场合并。
        """
        et = items[members[0]][0]
        best, best_d = None, _MERGE_GATE
        for rig in self.rigs:
            if rig.entity_type is not et:
                continue
            if used is not None and rig.track_id in used:
                continue
            d = float(np.linalg.norm(rig.center_at(t) - center))
            if d < best_d:
                best, best_d = rig, d
        if best is None:
            best = Rig(et, center, t)
            self.rigs.append(best)
        best.push_center(center, t)
        return best

    def _attach(self, item, t: float) -> Optional[Rig]:
        """单块板：法线方向指回哪个 rig 的中心，它就属于谁。"""
        et, p, psi, _trk = item
        best, best_err = None, _ANGLE_TOL
        for rig in self.rigs:
            if rig.entity_type is not et:
                continue
            d = p[:2] - rig.center_at(t)
            r = float(np.linalg.norm(d))
            if not (_RADIUS_MIN * 0.8 < r < _RADIUS_MAX):
                continue
            err = abs(wrap_pi(psi - math.atan2(d[1], d[0])))
            if err < best_err:
                best, best_err = rig, err
        return best

    # ------------------------------------------------------------------ 绑定
    def _bind_plate(self, rig: Rig, item, t: float, ego) -> None:
        """把"这一帧看到的这块板"接到 rig 上，并把它的量测喂给相位滤波器。

        相位量测取**板自身的 yaw ψ**，而不是"板相对车心的方位角"：
        板法线方向就是它相对车心的径向方向（chassis.py 与 outpost.py 里
        rel_pos 的角度都等于 world_rpy[2]），两者物理上是同一个角；但单板
        PnP 的**深度**误差能到 0.3 m，换算成方位角就是 1 rad 级的错误，而
        ψ 是直接观测量——实测（facing 分档统计）误差只有 0.02–0.06 rad。
        这是能打小陀螺的关键：模型不变，只换量测通道。

        三件事：
          1. 新板：记下它相对整机相位的安装角 off（以后这块板的所有量测都
             减去 off，得到的就是同一个 θ），以及它的半径 r、高度 z；
          2. 老板：r / z 用很慢的平滑修正（它们基本是常数）；
          3. 老板：只有**比较正对**时才允许修正 θ；斜着的帧直接跳过——
             这正是单板 CV 做不到的事：不打折扣地丢掉坏帧。
        """
        _, p, psi, trk = item
        p = np.asarray(p, float)
        # 每一帧都喂这块板**自己**的 ψ 滤波：ψ 是直接观测量，板斜着也只有
        # 0.05 rad 误差，所以不需要 facing 门控（这正是能打小陀螺的原因）。
        observe_psi = getattr(trk, "observe_psi", None)
        if observe_psi is not None:
            observe_psi(float(psi), t)
        c = rig.center_at(t)
        d = p[:2] - c
        r = float(np.linalg.norm(d))

        v = np.asarray(ego, float)[:2] - p[:2]
        n = float(np.linalg.norm(v))
        facing = 0.0 if n < 1e-6 else float(
            (math.cos(psi) * v[0] + math.sin(psi) * v[1]) / n)
        r_ok = _RADIUS_MIN < r < _RADIUS_MAX

        if getattr(trk, "rig", None) is not rig:
            trk.rig = rig
            trk.rig_z = float(p[2])
            trk.rig_r = r if r_ok else 0.2
            if rig.phase_updates == 0:
                # rig 的第一块板：它就是相位的基准
                trk.rig_off = 0.0
                rig.observe_phase(psi, t, _PHASE_SIGMA)
            else:
                trk.rig_off = wrap_pi(psi - rig.phase_at(t))
            return

        if r_ok:
            trk.rig_r = 0.9 * float(trk.rig_r) + 0.1 * r
        trk.rig_z = 0.9 * float(trk.rig_z) + 0.1 * float(p[2])
        theta_meas = wrap_pi(psi - float(trk.rig_off))
        innovations = wrap_pi(theta_meas - rig.phase_at(t))
        if abs(innovations) > _PHASE_SWAP_GATE and facing >= 0.2:
            # 差了半圈：多半是这条 track 其实换了一块板（关联串了），
            # 重新锚定它相对整机的安装角，而不是把错值硬喂给滤波器。
            trk.rig_off = wrap_pi(psi - rig.phase_at(t))
            trk.swaps = getattr(trk, "swaps", 0) + 1
            return
        if facing >= _PHASE_MIN_FACING:
            sigma = _PHASE_SIGMA / max(facing, 0.3)
            rig.observe_phase(theta_meas, t, sigma)

    def _prune(self, t: float) -> None:
        alive = [rig for rig in self.rigs if t - rig.last_seen <= self.max_idle]
        if len(alive) != len(self.rigs):
            self.rigs = alive

    # ------------------------------------------------------------------ 查询
    def active(self, t: float) -> List[Rig]:
        """此刻还"活着"且已确认的整机（MOT 的候选集）。"""
        return [rig for rig in self.rigs
                if rig.confirmed and t - rig.last_seen <= self.max_idle]

    def find(self, track_id: int) -> Optional[Rig]:
        """按身份号找整机（调试/统计用）。"""
        for rig in self.rigs:
            if rig.track_id == track_id:
                return rig
        return None
