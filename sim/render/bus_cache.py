# sim/render/bus_cache.py
"""BusCache：订阅 public_bus，缓存最新消息，提供一致快照。

缓存意味着"最后一条会一直留着"，这对渲染是个陷阱：custom 那边一旦停止发布
（目标离开视野、跟踪器丢掉目标、甚至线程挂了），缓存里那条旧预测还会被每帧
画出来，看起来就像目标还在原处。所以快照有两个失效规则，见 `snapshot()`。
"""
from __future__ import annotations

import threading
import time
from collections import deque

from core.bus import public_bus
from core.bus.dataflow import DrawText, Observation, PipelineStats, Prediction
from core.bus.messages import PublicMessages
from core.entities.property.entity_types import TargetType

#: 条目的有效期（秒，墙钟）。两条线：
#:   1. 视野里没有装甲板时，预测点立刻不画（不需要等这个超时）；
#:   2. 有板、但预测已经这么久没刷新（custom 卡住或线程退出），也别再画。
#: 0.2 s 比一次观测间隔（50 Hz → 20 ms）长一个量级，所以正常的帧间抖动不会闪烁。
_DATA_TTL = 0.20


class BusCache:
    def __init__(self):
        self._latest_obs = None
        #: 三条 pred 主题各一槽：挤进同一槽会互相覆盖
        self._latest_preds = {t: None for t in TargetType}
        self._last_pred_type = None
        self._latest_stats = PipelineStats()
        self._draw_texts = deque(maxlen=10)
        self._plot_latest = {}
        self._lock = threading.Lock()
        #: 每条数据的"到达时刻"（time.monotonic），用于超时判定
        self._obs_t = 0.0
        self._pred_t = {t: 0.0 for t in TargetType}

        bus = public_bus()
        bus.subscribe(PublicMessages.OBS, self._on_obs)
        for t in TargetType:
            bus.subscribe(PublicMessages.pred(t), self._make_pred_handler(t))
        bus.subscribe(PublicMessages.PIPELINE_STATS, self._on_stats)
        bus.subscribe(PublicMessages.DEBUG_TEXT, self._on_draw)
        bus.subscribe(PublicMessages.DEBUG_PLOT, self._on_plot)

    # ---------------------------------------------------------------- 回调
    def _make_pred_handler(self, target_type):
        """三条 pred 主题各绑一个闭包：只有闭包知道回调来自哪条通道。"""
        def handler(data):
            self._on_pred(target_type, data)
        return handler

    def _on_obs(self, data: Observation) -> None:
        with self._lock:
            self._latest_obs = data
            self._obs_t = time.monotonic()

    def _on_pred(self, target_type, data: Prediction) -> None:
        with self._lock:
            self._latest_preds[target_type] = data
            self._pred_t[target_type] = time.monotonic()
            self._last_pred_type = target_type

    def _on_stats(self, data: PipelineStats) -> None:
        with self._lock:
            self._latest_stats = data

    def _on_draw(self, data: DrawText) -> None:
        with self._lock:
            self._draw_texts.append(data)

    def _on_plot(self, data) -> None:
        with self._lock:
            self._plot_latest = dict(data) if isinstance(data, dict) else {}

    # ---------------------------------------------------------------- 快照
    def snapshot(self):
        """一帧只取一次，别画到一半被跟踪线程换掉数据。

        预测点什么时候该消失，这里有两条规则（对应两种不同的"没数据"）：

        1. **视野里没有装甲板 → 预测点立刻消失。**
           `obs.obs_armors` 为空说明这一帧相机什么都没看到（`SensorManager`
           在看不到目标时发的就是空帧）。此时画预测点等于凭空捏造一个目标，
           而它给的又是"最后看到它时它在哪"——目标早开走了，点还钉在原地。

        2. **超过 `_DATA_TTL` 没刷新 → 也不画。**
           这是防"生产者停了"：custom 线程异常退出、或跟踪器卡住，缓存里最后
           一条会永远留着。没有这条，屏幕上会留下一个再也不更新的幽灵预测。

        另外观测本身也走第 2 条：线程死了以后观测箭头同样不该继续画。
        """
        now = time.monotonic()
        with self._lock:
            obs = self._latest_obs
            if obs is not None and now - self._obs_t > _DATA_TTL:
                obs = None

            tt = self._last_pred_type
            pred = self._latest_preds.get(tt)
            if pred is not None:
                if now - self._pred_t.get(tt, 0.0) > _DATA_TTL:
                    pred = None
                elif obs is None or not obs.obs_armors:
                    pred = None
            stats = self._latest_stats
            plot = dict(self._plot_latest)
            texts = list(self._draw_texts)
        return obs, pred, stats, plot, texts

    def reset(self):
        with self._lock:
            self._latest_obs = None
            for t in self._latest_preds:
                self._latest_preds[t] = None
                self._pred_t[t] = 0.0
            self._obs_t = 0.0
            self._last_pred_type = None
            self._latest_stats = PipelineStats()
            self._draw_texts.clear()
            self._plot_latest = {}