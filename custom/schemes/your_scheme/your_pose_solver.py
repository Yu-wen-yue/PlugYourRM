# custom/schemes/your_scheme/your_pose_solver.py
"""M0 位姿解算：一帧检测进，一帧观测出。

契约（core/interfaces/pose_solver.py）：
    输入     DetectionFrame + SelfState
    输出     Observation，每块看到的板一条 ArmorObservation

链路（docs/coordinate_systems.md §5）：

    四角点像素（RDF 轴序，主点在像面中心）
        ↓ 单板 PnP（custom/components/armor_solvers/ippe）
    C' 系位姿（原点 = 相机光心，方向 = world）
        ↓ + 相机光心在 G 系下的位置
    G 系位姿（原点 = 云台中心，方向 = world）
        ↓ + 云台在 world 下的位置（仅 frame="W"）
    W 系位姿

G 系方向与 world 一致，所以 C'→G、G→W 都只差平移——不是复合变换。

圆靶（Rune）是例外：靶心由传感器直接给 world 坐标，不走 PnP，原样透传。
"""
from __future__ import annotations

import math

import numpy as np

from config import cfg
from core.algorithms.math.transform import (
    abs_camera_to_gimbal,
    gimbal_to_world,
    rpy_to_R,
)
from core.bus.dataflow import ArmorObservation, Observation
from core.entities.property.entity_types import EntityType
from core.interfaces.pose_solver import PoseSolver, register_pose_solver
from custom.components.armor_solvers import get_solver

_EYE = np.eye(3)


@register_pose_solver("yours")
class YourPoseSolver(PoseSolver):
    description = "M0：单板 PnP（ippe），解出 C' 位姿后换到 G / W"

    def __init__(self):
        self.frame = str(cfg.sim.frame).upper()
        if self.frame not in ("G", "W"):
            raise ValueError(f"cfg.sim.frame 必须是 'G' 或 'W'，实得 {cfg.sim.frame!r}")
        self.solver = get_solver(cfg.sim.pnp_method)

    # ------------------------------------------------------------------ 入口
    def solve(self, frame, self_state) -> Observation:
        obs = Observation([], float(frame.timestamp))

        # 整帧只算一次的量
        camera_k = np.asarray(self_state.camera.K, float)
        R_c1_to_cprime = rpy_to_R(np.asarray(self_state.camera.rpy, float))
        gimbal_pos_world = np.asarray(self_state.gimbal.pos, float)
        # 相机光心在 G 系下的位置：G 系方向 = world，故只是世界坐标之差
        camera_pos_gimbal = (np.asarray(self_state.camera.pos, float)
                             - gimbal_pos_world)

        for det in frame.detections:
            if EntityType.coerce(det.entity_type) is EntityType.Rune:
                armor = self._rune(det, gimbal_pos_world)
            else:
                armor = self._armor(det, camera_k, R_c1_to_cprime,
                                    camera_pos_gimbal, gimbal_pos_world)
            if armor is not None:
                obs.obs_armors.append(armor)
        return obs

    # ------------------------------------------------------------------ 装甲板
    def _armor(self, det, camera_k, R_c1_to_cprime,
               camera_pos_gimbal, gimbal_pos_world):
        pos_cprime, rpy = self.solver.estimate(
            camera_k=camera_k,
            armor_size=det.armor_size,
            image_points_2d=det.image_points_2d,
            rot_camera_to_abs_camera=R_c1_to_cprime,
            mount_pitch=self._mount_pitch(det.entity_type),
        )
        if pos_cprime is None:
            return None

        pos, _ = abs_camera_to_gimbal(pos_cprime, _EYE,
                                      camera_pos_gimbal=camera_pos_gimbal)
        if self.frame == "W":
            pos, _ = gimbal_to_world(pos, _EYE,
                                     gimbal_pos_world=gimbal_pos_world)

        return ArmorObservation(
            entity_type=EntityType.coerce(det.entity_type),
            rel_pos=np.asarray(pos, float),
            rel_rpy=np.asarray(rpy, float),       # 绝对系朝向，G/W 相同
            armor_size=det.armor_size,
            image_points_2d=det.image_points_2d,
            lit=bool(det.lit),
        )

    # ------------------------------------------------------------------ 圆靶
    def _rune(self, det, gimbal_pos_world):
        center = getattr(det, "center", None)
        if center is None:
            return None                           # 没给靶心：这条检测用不了
        pos = np.asarray(center, float)           # 世界系
        if self.frame == "G":
            pos = pos - gimbal_pos_world
        return ArmorObservation(
            entity_type=EntityType.Rune,
            rel_pos=pos,
            rel_rpy=np.zeros(3),                  # 圆靶没有板面方向可解
            armor_size=det.armor_size,
            image_points_2d=det.image_points_2d,
            lit=bool(det.lit),
        )

    # ------------------------------------------------------------------ 安装角
    @staticmethod
    def _mount_pitch(entity_type) -> float:
        """板的安装俯仰 θ0（rad）—— 是**目标板**的装配倾角，不是自车 pitch。

        配置里写的是度：车 -15°（FLU 抬头为负），前哨站 +15°（低头为正）。
        平地假设下目标 pitch = 0，所以直接用装配倾角。
        """
        et = EntityType.coerce(entity_type)
        if et is EntityType.Outpost:
            return math.radians(float(cfg.outpost.armor_tilt))
        return math.radians(float(cfg.robot.armor_tilt))
