"""沿里程计轨迹采样在线地形栅格的独立评估指标（不参与奖励）。"""

import math


class TrajectoryRiskAccumulator:
    def __init__(self, max_odom_jump_m=2.0, max_map_age_s=5.0):
        if max_odom_jump_m <= 0 or max_map_age_s <= 0:
            raise ValueError('limits must be positive')
        self.max_odom_jump_m = max_odom_jump_m
        self.max_map_age_s = max_map_age_s
        self.grid = None
        self.map_stamp_s = None
        self.map_frame = None
        self.reset()

    def set_map(self, grid, stamp_s, frame_id):
        self.grid = grid
        self.map_stamp_s = float(stamp_s)
        self.map_frame = frame_id

    def reset(self, x=None, y=None, stamp_s=None, frame_id=None):
        self.previous = None
        if x is not None:
            self.previous = (float(x), float(y), float(stamp_s), frame_id)
        self.distance_m = 0.0
        self.known_distance_m = 0.0
        self.unknown_distance_m = 0.0
        self.blocked_distance_m = 0.0
        self.risk_integral_m = 0.0
        self.max_risk = None
        self.sample_count = 0
        self.ignored_jump_count = 0
        self.ignored_time_count = 0
        self.ignored_invalid_count = 0
        self.stale_map_distance_m = 0.0
        self.frame_mismatch_distance_m = 0.0

    def add_pose(self, x, y, stamp_s, frame_id):
        if not all(math.isfinite(v) for v in (x, y, stamp_s)):
            self.ignored_invalid_count += 1
            return
        current = (float(x), float(y), float(stamp_s), frame_id)
        if self.previous is None:
            self.previous = current
            return
        x0, y0, t0, previous_frame = self.previous
        if stamp_s <= t0:
            self.ignored_time_count += 1
            return
        self.previous = current
        distance = math.hypot(x - x0, y - y0)
        if previous_frame != frame_id:
            self.frame_mismatch_distance_m += distance
            return
        if distance > self.max_odom_jump_m:
            self.ignored_jump_count += 1
            return
        self.distance_m += distance
        if distance == 0:
            return
        if self.grid is None or self.map_stamp_s is None or self.map_stamp_s <= 0 \
                or stamp_s - self.map_stamp_s > self.max_map_age_s \
                or self.map_stamp_s - stamp_s > self.max_map_age_s:
            self.stale_map_distance_m += distance
            self.unknown_distance_m += distance
            return
        if self.map_frame != frame_id:
            self.frame_mismatch_distance_m += distance
            self.unknown_distance_m += distance
            return
        samples = max(1, math.ceil(distance / (self.grid.resolution / 2)))
        length = distance / samples
        for index in range(samples):
            fraction = (index + 0.5) / samples
            result = self.grid.query(
                x0 + fraction * (x - x0), y0 + fraction * (y - y0))
            self.sample_count += 1
            if not result.known:
                self.unknown_distance_m += length
                continue
            self.known_distance_m += length
            self.risk_integral_m += length * result.normalized_risk
            self.max_risk = (result.normalized_risk if self.max_risk is None
                             else max(self.max_risk, result.normalized_risk))
            if result.blocked:
                self.blocked_distance_m += length

    def snapshot(self):
        return {
            'source': 'online_plane_OccMap_sampled_at_odometry_pose',
            'distance_m': self.distance_m,
            'known_distance_m': self.known_distance_m,
            'unknown_distance_m': self.unknown_distance_m,
            'known_fraction': (self.known_distance_m / self.distance_m
                               if self.distance_m > 0 else None),
            'risk_integral_m': self.risk_integral_m,
            'risk_per_known_m': (self.risk_integral_m / self.known_distance_m
                                 if self.known_distance_m > 0 else None),
            'max_risk': self.max_risk,
            'blocked_distance_m': self.blocked_distance_m,
            'sample_count': self.sample_count,
            'ignored_jump_count': self.ignored_jump_count,
            'ignored_time_count': self.ignored_time_count,
            'ignored_invalid_count': self.ignored_invalid_count,
            'stale_map_distance_m': self.stale_map_distance_m,
            'frame_mismatch_distance_m': self.frame_mismatch_distance_m,
        }
