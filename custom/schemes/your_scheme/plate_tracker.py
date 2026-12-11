# custom/schemes/your_scheme/plate_tracker.py
"""M2：给每块看到的板配一个匀速模型卡尔曼滤波，并做帧间关联。

为什么要有这一层：
    Observation 是**一帧一帧的瞬时位置**，没有任何速度和身份。云台从"看到"到
    "子弹飞到"要花 total_delay（≈ 飞行时间 + fire_delay ≈ 0.1~0.2 s），这期间目标
    还在动。直接把观测点当瞄准点，就会一直打在目标"刚才所在"的位置上。

模型：
    状态 x = [x, y, z, vx, vy, vz]，匀速直线（CV）模型，匀速过程噪声（白噪声加速度）。
    F(dt) = [[I, dt·I], [0, I]]
    Q(dt) = σa² · [[dt³/3·I, dt²/2·I], [dt²/2·I, dt·I]]

    用 core/algorithms/filters/kalman.py 里的 KalmanFilter（线性 KF，不是 EKF）——
    CV 模型对状态是线性的，M2 用不上 EKF。

    为什么不用 EKF：EKF 的用武之地是非线性观测/状态（比如把板角当观测、或者把
    圆周运动写进状态）。这里的观测就是板心三维坐标，H = [I 0] 是线性的。

鲁棒性（这一层不做，滤波器就会被拽飞）：
    单板 PnP 的深度（沿视线方向）精度远差于横向精度，实测帧间跳变 p90 ≈ 55 mm、
    最大 ≈ 350 mm。如果按"观测很准"的 R 直接更新，一次 0.35 m 的跳变在 20 ms 里
    就是 17 m/s 的假速度，预测点会被甩出去几米。
    所以 update() 里做两件事：
        1. 软门限：离预测越远，R 放大越多（Huber 式），跳变只被"弱采纳"
        2. 限速：速度估计超过 max_speed 就截断并放大速度方差，
           让下一次观测重新把速度拉回来

    另外 R 是**各向异性**的：沿视线方向（深度）的方差比横向大一个量级，
    因为单板 PnP 的弱方向就是深度。见 _meas_noise()。

关联：
    Observation 不带身份，所以只能靠"连续性"来认人。这里用**像素位置**做主判据，
    三维位置只做粗筛：单板 PnP 的深度噪声（p90 55 mm、最大 350 mm）和两块板的
    间距（~0.2~0.4 m）是同一个量级，纯用三维距离关联会串板；而像素位置噪声只有
    0.75 px，两板在画面上隔着几十上百像素，几乎不会认错。

坐标：
    整个模块对坐标系无感——rel_pos 是什么系（G 或 W），track 就在什么系里跑。
    只要求同一个 track 的所有观测都来自同一个系（本方案里不会变）。
"""
from __future__ import annotations

from typing import List, Optional, Tuple

import numpy as np

from core.algorithms.filters.kalman import KalmanFilter

_STATE_DIM = 6

#: 观测矩阵 H = [I 0]：只看位置
_H = np.zeros((3, _STATE_DIM))
_H[0, 0] = _H[1, 1] = _H[2, 2] = 1.0


def _F(dt: float) -> np.ndarray:
    """匀速模型的转移矩阵。"""
    f = np.eye(_STATE_DIM)
    f[0, 3] = f[1, 4] = f[2, 5] = dt
    return f


def _Q(dt: float, sigma_acc: float) -> np.ndarray:
    """匀速模型的过程噪声：把加速度当成 σa 的白噪声。"""
    q = sigma_acc * sigma_acc
    d3, d2 = dt ** 3 / 3.0, dt ** 2 / 2.0
    Q = np.zeros((_STATE_DIM, _STATE_DIM))
    for i in range(3):
        Q[i, i] = q * d3
        Q[i, i + 3] = Q[i + 3, i] = q * d2
        Q[i + 3, i + 3] = q * dt
    return Q


# ---------------------------------------------------------------------------
# 板 yaw（ψ）的二维滤波：状态 [ψ, ω]
#
# 为什么单独滤 ψ：小陀螺/前哨站的板在画面里转，位置差分会吃掉 0.3 m 的深度误差
# （÷20 ms 就是 15 m/s），而 ψ 是 PnP 直接输出的角，板斜着时实测误差也只有
# 0.05 rad，是这台机器上唯一干净的角度观测量。
# ---------------------------------------------------------------------------
_PSI_VAR = 0.3 ** 2        # ψ 初值方差
_OMEGA_PRIOR = 6.0         # ω 初值标准差（rad/s）：小陀螺 8、前哨站 2.5，取中间
_PSI_SIGMA = 0.05          # ψ 观测噪声（rad），实测 0.04~0.06
_MAX_PSI_RATE = 14.0       # |ω| 物理上限
_H_PSI = np.array([[1.0, 0.0]])


def _F_PSI(dt: float) -> np.ndarray:
    return np.array([[1.0, dt], [0.0, 1.0]])


def _Q_PSI(dt: float) -> np.ndarray:
    """ω 的随机游走：σa 取 3 rad/s²，让转速能在一两百毫秒内收敛。"""
    q = 3.0 * 3.0
    return q * np.array([[dt ** 3 / 3.0, dt ** 2 / 2.0], [dt ** 2 / 2.0, dt]])


def _wrap_pi(angle: float) -> float:
    return (angle + np.pi) % (2.0 * np.pi) - np.pi


def _mean_uv(armor) -> Optional[np.ndarray]:
    """观测的像面中心（四角点均值）。没有像素信息时返回 None。"""
    pts = getattr(armor, "image_points_2d", None)
    if pts is None:
        return None
    pts = np.asarray(pts, float)
    if pts.ndim != 2 or pts.shape[0] == 0:
        return None
    return pts.mean(axis=0)


class PlateTrack:
    """一条 track = 一块板的 CV 滤波。pos/vel 都是板心。"""
    def __init__(self, pos, t: float, *,
                 uv=None,
                 sigma_acc: float = 2.0,
                 sigma_lat: float = 1e-2,
                 sigma_dep: float = 8e-2,
                 pos_var: float = 1e-3,
                 vel_var: float = 1.0,
                 gate_soft: float = 0.12,
                 max_speed: float = 8.0):
        x0 = np.zeros(_STATE_DIM)
        x0[:3] = np.asarray(pos, float)
        P0 = np.diag([pos_var] * 3 + [vel_var] * 3)

        self.kf = KalmanFilter(x0=x0, P0=P0)
        # 单板 PnP 的误差不是各向同性的：板正对相机时"横向"很准（毫米级），
        # "沿视线方向"（深度）差一个量级。R 按视线方向拆成两个方差。
        self.sigma_acc = float(sigma_acc)
        self.var_lat = float(sigma_lat) ** 2
        self.var_dep = float(sigma_dep) ** 2
        self.gate_soft = float(gate_soft)     # 超过这个距离的观测开始被弱化
        self.max_speed = float(max_speed)     # 速度估计的物理上限（m/s）

        self.t = float(t)          # 滤波器状态对应的时刻
        self.last_seen = float(t)  # 最近一次拿到观测的时刻
        self.hits = 1
        self.misses = 0
        self.outliers = 0          # 被判成"跳变"的观测次数，调试看用
        self.uv = None if uv is None else np.asarray(uv, float)   # 最近一次的画面位置

        #: 板 yaw 的滤波器，第一次拿到 ψ 时才建
        self.psi_kf: Optional[KalmanFilter] = None
        self.t_psi = float(t)

    # ---------------------------------------------------------- 状态
    @property
    def pos(self) -> np.ndarray:
        return self.kf.x[:3].copy()

    @property
    def vel(self) -> np.ndarray:
        return self.kf.x[3:].copy()

    @property
    def confirmed(self) -> bool:
        """见过几次才允许开火。一帧就开火等于拿噪声当目标。"""
        return self.hits >= 3

    # ---------------------------------------------------------- 时间推进
    def predict_to(self, t: float) -> np.ndarray:
        """把滤波器推进到 t（没有观测的纯预测），返回此刻的位置。"""
        dt = float(t) - self.t
        if dt > 1e-9:
            self.kf.predict(_F(dt), _Q(dt, self.sigma_acc))
            self.t = float(t)
        return self.pos

    def position_at(self, t: float) -> np.ndarray:
        """不改变滤波器的纯外推：t 时刻板心在哪（CV 假设）。"""
        dt = float(t) - self.t
        return self.kf.x[:3] + self.kf.x[3:] * dt

    # ---------------------------------------------------------- 板 yaw（ψ）
    def observe_psi(self, psi: float, t: float, sigma: float = _PSI_SIGMA) -> None:
        """喂一次板 yaw 观测（rad，绝对系）。

        第一帧只用来建状态（转速还没有信息，先给 0，靠 _OMEGA_PRIOR 的大方差让
        后续几帧把 ω 收敛出来）。
        """
        t = float(t)
        if self.psi_kf is None:
            self.psi_kf = KalmanFilter(
                x0=np.array([float(psi), 0.0]),
                P0=np.diag([_PSI_VAR, _OMEGA_PRIOR ** 2]),
            )
            self.t_psi = t
            return
        dt = t - self.t_psi
        if dt > 1e-9:
            self.psi_kf.predict(_F_PSI(dt), _Q_PSI(dt))
            self.t_psi = t
        pred = self.psi_at(t)
        z = pred + _wrap_pi(float(psi) - pred)
        self.psi_kf.update(np.array([z]), _H_PSI, np.array([[float(sigma) ** 2]]))
        self.psi_kf.x[1] = float(np.clip(self.psi_kf.x[1], -_MAX_PSI_RATE, _MAX_PSI_RATE))

    def psi_at(self, t: float) -> float:
        """t 时刻这块板的 yaw（rad）。没有 ψ 观测时返回 0。"""
        if self.psi_kf is None:
            return 0.0
        dt = float(t) - self.t_psi
        return float(self.psi_kf.x[0] + self.psi_kf.x[1] * dt)

    @property
    def omega_psi(self) -> Optional[float]:
        """这块板自己测出来的角速度（rad/s），没有 ψ 观测时为 None。"""
        return None if self.psi_kf is None else float(self.psi_kf.x[1])

    # ---------------------------------------------------------- 观测
    def update(self, pos, t: float, uv=None) -> bool:
        """用一次观测更新滤波器。返回 True 表示这次观测被完全采纳。"""
        t = float(t)
        self.predict_to(t)
        z = np.asarray(pos, float)

        # 软门限：离预测越远越不敢信，R 按 (d/gate_soft)² 放大
        d = float(np.linalg.norm(z - self.kf.x[:3]))
        R = self._meas_noise(z)
        if d > self.gate_soft:
            R = R * (d / self.gate_soft) ** 2
            self.outliers += 1
        self.kf.update(z, _H, R)

        if uv is not None:
            self.uv = np.asarray(uv, float)
        self._clamp_speed()
        self.hits += 1
        self.misses = 0
        self.last_seen = t
        return d <= self.gate_soft

    def _meas_noise(self, z) -> np.ndarray:
        """观测噪声矩阵：沿视线方向（深度）大，横向小。

        z 是观测系里的板心，观测系原点就是云台中心（≈ 相机），所以视线方向
        直接取 z 的单位向量即可。
        """
        n = np.asarray(z, float)
        norm = float(np.linalg.norm(n))
        if norm < 1e-6:
            return np.eye(3) * self.var_lat
        n = n / norm
        return (self.var_lat * (np.eye(3) - np.outer(n, n))
                + self.var_dep * np.outer(n, n))

    def _clamp_speed(self) -> None:
        """速度超过物理上限就截断，并放大速度方差让下次观测能纠正回来。"""
        v = self.kf.x[3:]
        speed = float(np.linalg.norm(v))
        if speed <= self.max_speed or speed < 1e-9:
            return
        k = self.max_speed / speed
        self.kf.x[3:] = v * k
        idx = np.arange(3, _STATE_DIM)
        self.kf.P[np.ix_(idx, idx)] /= k * k

    def mark_missed(self, t: float) -> None:
        self.misses += 1


class TrackBank:
    """一堆 track 的容器：关联 + 新建 + 淘汰。"""

    def __init__(self, *, gate: float = 0.6, gate_px: float = 40.0,
                 gate_3d: float = 1.5, max_misses: int = 25) -> None:
        self.gate = float(gate)          # 三维关联半径（米），只在没有像素信息时用
        self.gate_px = float(gate_px)    # 像素关联半径（两个灯条中心距的量级）
        self.gate_3d = float(gate_3d)    # 像素配对时的三维粗筛上限（深度噪声很大）
        self.max_misses = int(max_misses)
        self.tracks: List[PlateTrack] = []
        self._last_t: Optional[float] = None
        self._last_pairs: List[Tuple[object, PlateTrack]] = []

    def reset(self) -> None:
        self.tracks.clear()
        self._last_t = None
        self._last_pairs = []

    def step(self, armors, t: float) -> List[Tuple[object, PlateTrack]]:
        """按位置连续性把这一帧的观测分给已有的 track。

        返回 [(armor, track), ...]，与输入顺序一致；没匹配上的观测会新建 track。

        同一个时间戳只处理一次：pipeline 跑 300 Hz、传感器 50 Hz，
        同一个 DetectionFrame 会被 tick 好几遍。把同一份观测喂给 KF 多次，
        协方差会被"重复观测"压死，下一帧真观测就变成巨大 innovation，
        速度估计直接炸到几十 m/s。这里直接返回上次的结果。
        """
        t = float(t)
        # 时间轴倒退（R 复位把 sim 时间归零）：上一帧的水位落在"未来"，
        # 若照常去重，之后所有正常帧都会被当成重复帧丢掉，直到时间追上来。
        if self._last_t is not None and t < self._last_t - 1e-6:
            self._last_t = None
            self._last_pairs = []
        if self._last_t is not None and t <= self._last_t + 1e-9:
            return self._last_pairs

        # 先把所有 track 推进到当前时刻，预测错了关联也会错
        for trk in self.tracks:
            trk.predict_to(t)

        armors = list(armors)
        poses = [np.asarray(a.rel_pos, float) for a in armors]
        uvs = [_mean_uv(a) for a in armors]

        # 一对一的贪心关联：像素近的优先（像素不会因为深度噪声而串板），
        # 没有像素信息（或者那条 track 刚丢过帧）才退回三维距离。
        candidates = []
        for i, uv in enumerate(uvs):
            for j, trk in enumerate(self.tracks):
                d3 = float(np.linalg.norm(trk.pos - poses[i]))
                if uv is not None and trk.uv is not None and trk.misses == 0:
                    du = float(np.linalg.norm(trk.uv - uv))
                    if du <= self.gate_px and d3 <= self.gate_3d:
                        candidates.append((du, i, j))
                elif d3 < self.gate:
                    candidates.append((d3 * 1e3, i, j))   # 米换成分数，和像素分开排序
        candidates.sort()

        assign, used = {}, set()
        for _cost, i, j in candidates:
            if i in assign or j in used:
                continue
            assign[i] = j
            used.add(j)

        pairs: List[Tuple[object, PlateTrack]] = []
        for i, armor in enumerate(armors):
            if i in assign:
                trk = self.tracks[assign[i]]
                trk.update(poses[i], t, uvs[i])
            else:
                trk = PlateTrack(poses[i], t, uv=uvs[i])
                self.tracks.append(trk)
                used.add(len(self.tracks) - 1)
            pairs.append((armor, trk))

        # 这一帧没被匹配的 track 记一次 miss，太久没见到就删
        for idx, trk in enumerate(self.tracks):
            if idx not in used:
                trk.mark_missed(t)
        self.tracks = [trk for trk in self.tracks if trk.misses <= self.max_misses]

        self._last_t = t
        self._last_pairs = pairs
        return pairs

    # ---------------------------------------------------------- 查询
    def confirmed(self) -> List[PlateTrack]:
        return [trk for trk in self.tracks if trk.confirmed]

    def closest(self, pairs, confirmed_only: bool = True) -> Optional[Tuple[object, PlateTrack]]:
        """挑离画面中心最近的一块（M1 的规则），但现在带 track。"""
        best = None
        best_score = float("inf")
        for armor, trk in pairs:
            if confirmed_only and not trk.confirmed:
                continue
            uv = _mean_uv(armor)
            if uv is None:
                continue
            score = float(uv[0] * uv[0] + uv[1] * uv[1])
            if score < best_score:
                best, best_score = (armor, trk), score
        return best
