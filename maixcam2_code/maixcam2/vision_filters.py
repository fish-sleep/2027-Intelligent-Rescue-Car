"""模式 1 的目标锁和场地强证据短记忆。"""

try:
    from . import config
except ImportError:
    import config

class FieldMemoryFilter:
    """S 方案场地记忆。

    场外目标立即放行，不做逐目标确认；只有强证据(严格场地色框)才把该目标
    进入短记忆，之后即使场地色短暂漏检也继续排除。环采样误判只挡当前帧，
    不延长记忆。
    """

    def __init__(self, enabled=None):
        if enabled is None:
            enabled = getattr(config, "FIELD_STRONG_MEMORY_ENABLE", 1)
        self.enabled = bool(enabled)
        self._frame = 0
        self._tracks = []

    def reset(self):
        self._tracks = []

    def apply(self, objects, field_flags):
        """field_flags 每项为 (in_field, strong)；返回 (allowed, blocked)。"""
        if not self.enabled:
            allowed = [
                obj for obj, (in_field, _) in zip(objects, field_flags)
                if not in_field
            ]
            blocked = [
                obj for obj, (in_field, _) in zip(objects, field_flags)
                if in_field
            ]
            return allowed, blocked

        self._frame += 1
        items = []
        for index, obj in enumerate(objects):
            flags = field_flags[index] if index < len(field_flags) else (False, False)
            center_x = int(round(obj.x + obj.w / 2))
            center_y = int(round(obj.y + obj.h / 2))
            items.append({
                "obj": obj,
                "class_id": int(obj.class_id),
                "cx": center_x,
                "cy": center_y,
                "in_field": bool(flags[0]),
                "strong": bool(flags[1]),
                "decision": "allowed",
            })

        used = [False] * len(items)
        gate = config.FIELD_TRACK_GATE_PX
        memory = max(0, int(config.FIELD_STRONG_MEMORY_FRAMES))
        for track in self._tracks:
            best_index = -1
            best_dist = None
            for index, item in enumerate(items):
                if used[index] or item["class_id"] != track["class_id"]:
                    continue
                dist = (abs(item["cx"] - track["x"])
                        + abs(item["cy"] - track["y"]))
                if dist <= gate and (best_dist is None or dist < best_dist):
                    best_index = index
                    best_dist = dist
            if best_index < 0:
                continue
            item = items[best_index]
            used[best_index] = True
            track["x"] = item["cx"]
            track["y"] = item["cy"]
            track["last_seen"] = self._frame
            if item["in_field"]:
                if item["strong"]:
                    track["strong_frame"] = self._frame
                item["decision"] = "blocked"
            elif self._frame - track["strong_frame"] <= memory:
                item["decision"] = "blocked"

        for index, item in enumerate(items):
            if used[index]:
                continue
            self._tracks.append({
                "class_id": item["class_id"],
                "x": item["cx"],
                "y": item["cy"],
                "last_seen": self._frame,
                "strong_frame": self._frame if item["strong"] else -9999,
            })
            if item["in_field"]:
                item["decision"] = "blocked"

        max_age = max(1, int(config.FIELD_TRACK_MAX_AGE))
        self._tracks = [
            track for track in self._tracks
            if self._frame - track["last_seen"] <= max_age
        ]

        allowed = []
        blocked = []
        for item in items:
            if item["decision"] == "blocked":
                blocked.append(item["obj"])
            else:
                allowed.append(item["obj"])
        return allowed, blocked

class TargetLockFilter:
    """摄像头端目标锁。

    同一目标中心在锁定区累计出现足够帧数后锁定；锁定后只保留它的同类型
    目标，其他同类型目标不发送；其他类型全部照常发送。目标短暂丢失时继续
    发送锁定目标上一次的完整检测记录，超过丢失时限后解锁。

    第一轮只允许绿色参与锁定；第二轮有橙色时只允许橙色，否则绿/黑；
    蓝色永远不参与锁定，始终全部发送。
    """

    def __init__(self, enabled=None):
        if enabled is None:
            enabled = getattr(config, "TARGET_LOCK_ENABLE", 1)
        self.enabled = bool(enabled)
        self.second_round = False
        self.locked = False
        self._frame = 0
        self._tracks = []
        self._lock_class_id = -1
        self._lock_x = 0
        self._lock_y = 0
        self._lock_last = None
        self._lock_missed = 0

    def reset(self):
        """模式切换或新一轮时清空锁和候选轨迹；轮次状态保留。"""
        self._tracks = []
        self._clear_lock()

    def set_second_round(self, value):
        """设置当前是否已进入第二轮（进入时清空候选轨迹）。"""
        self.second_round = bool(value)
        self.reset()

    def _clear_lock(self):
        self.locked = False
        self._lock_class_id = -1
        self._lock_x = 0
        self._lock_y = 0
        self._lock_last = None
        self._lock_missed = 0

    @staticmethod
    def _center(detection):
        return (
            int(round(float(detection["x"]) + float(detection["w"]) / 2.0)),
            int(round(float(detection["y"]) + float(detection["h"]) / 2.0)),
        )

    def _in_lock_range(self, center_x, center_y):
        return (
            config.TARGET_LOCK_X_MIN <= center_x <= config.TARGET_LOCK_X_MAX
            and config.TARGET_LOCK_Y_MIN <= center_y <= config.TARGET_LOCK_Y_MAX
        )

    def _eligible_classes(self, items):
        classes = {item["class_id"] for item in items}
        if not self.second_round:
            return {0}  # 第一轮 STM32 只选绿色
        if 2 in classes:
            return {2}  # 第二轮橙色优先
        return {0, 1}  # 无橙色时绿/黑可选；蓝色绝不参与

    def _update_tracks(self, items):
        for track in self._tracks:
            track["matched"] = False
        used = [False] * len(items)
        gate = config.TARGET_LOCK_TRACK_GATE_PX
        for track in self._tracks:
            best_index = -1
            best_dist = None
            for index, item in enumerate(items):
                if used[index] or item["class_id"] != track["class_id"]:
                    continue
                dist = (abs(item["cx"] - track["x"])
                        + abs(item["cy"] - track["y"]))
                if dist <= gate and (best_dist is None or dist < best_dist):
                    best_index = index
                    best_dist = dist
            if best_index >= 0:
                item = items[best_index]
                used[best_index] = True
                track["x"] = item["cx"]
                track["y"] = item["cy"]
                track["last_seen"] = self._frame
                track["matched"] = True
                track["det"] = item["det"]
                if self._in_lock_range(item["cx"], item["cy"]):
                    track["hits"] += 1
            else:
                track["matched"] = False
        for index, item in enumerate(items):
            if used[index] or item["class_id"] not in (0, 1, 2):
                continue
            self._tracks.append({
                "class_id": item["class_id"],
                "x": item["cx"],
                "y": item["cy"],
                "last_seen": self._frame,
                "hits": 1 if self._in_lock_range(item["cx"], item["cy"]) else 0,
                "matched": True,
                "det": item["det"],
            })
        max_age = config.TARGET_LOCK_TRACK_MAX_AGE
        self._tracks = [
            track for track in self._tracks
            if self._frame - track["last_seen"] <= max_age
        ]

    def _try_lock(self, eligible_classes):
        candidates = [
            track for track in self._tracks
            if track["matched"]
            and track["class_id"] in eligible_classes
            and track["hits"] >= config.TARGET_LOCK_HITS
        ]
        if not candidates:
            return
        center_x = (config.TARGET_LOCK_X_MIN + config.TARGET_LOCK_X_MAX) / 2.0
        center_y = (config.TARGET_LOCK_Y_MIN + config.TARGET_LOCK_Y_MAX) / 2.0
        candidates.sort(key=lambda track: (
            -track["hits"],
            abs(track["x"] - center_x) + abs(track["y"] - center_y),
        ))
        chosen = candidates[0]
        self.locked = True
        self._lock_class_id = chosen["class_id"]
        self._lock_x = chosen["x"]
        self._lock_y = chosen["y"]
        self._lock_last = dict(chosen["det"])
        self._lock_missed = 0
        self._tracks = []

    def _filter_locked(self, detections, items):
        gate = config.TARGET_LOCK_TRACK_GATE_PX
        best_index = -1
        best_dist = None
        for index, item in enumerate(items):
            if item["class_id"] != self._lock_class_id:
                continue
            dist = (abs(item["cx"] - self._lock_x)
                    + abs(item["cy"] - self._lock_y))
            if dist <= gate and (best_dist is None or dist < best_dist):
                best_index = index
                best_dist = dist
        if best_index >= 0:
            item = items[best_index]
            self._lock_x = item["cx"]
            self._lock_y = item["cy"]
            self._lock_last = dict(item["det"])
            self._lock_missed = 0
            return [
                other["det"] for other in items
                if other["class_id"] != self._lock_class_id or other is item
            ]

        self._lock_missed += 1
        if self._lock_missed > config.TARGET_LOCK_LOST_FRAMES:
            self._clear_lock()
            return detections

        kept = [
            other["det"] for other in items
            if other["class_id"] != self._lock_class_id
        ]
        if self._lock_last is not None:
            stale = dict(self._lock_last)
            stale["stale"] = True
            kept.append(stale)
        return kept

    def cancel_if_excluded(self, excluded_objects):
        """锁定目标被场地排除时立即清锁，不再继续发送它的旧坐标。"""
        if not self.locked or not excluded_objects:
            return False
        gate = config.TARGET_LOCK_TRACK_GATE_PX
        for target in excluded_objects:
            if int(target.class_id) != self._lock_class_id:
                continue
            center_x = int(round(target.x + target.w / 2))
            center_y = int(round(target.y + target.h / 2))
            if (abs(center_x - self._lock_x)
                    + abs(center_y - self._lock_y)) <= gate:
                self._tracks = []
                self._clear_lock()
                return True
        return False

    def apply(self, detections):
        """对当前帧检测列表应用目标锁，返回实际要发送的检测列表。"""
        if not self.enabled:
            return detections
        self._frame += 1
        items = []
        for detection in detections:
            center_x, center_y = self._center(detection)
            items.append({
                "det": detection,
                "class_id": int(detection["class_id"]),
                "cx": center_x,
                "cy": center_y,
            })
        if self.locked:
            return self._filter_locked(detections, items)

        self._update_tracks(items)
        self._try_lock(self._eligible_classes(items))
        if self.locked:
            return self._filter_locked(detections, items)
        return detections
