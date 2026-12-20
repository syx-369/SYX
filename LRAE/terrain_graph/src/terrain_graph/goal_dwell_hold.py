"""只用在线里程计推迟近终点新决策，不自行宣布任务成功。"""

from dataclasses import dataclass
import math


@dataclass
class GoalDwellHold:
    radius_m: float
    max_wait_sim_s: float
    entered_sim_s: float = None

    def __post_init__(self):
        if (not math.isfinite(self.radius_m) or self.radius_m <= 0 or
                not math.isfinite(self.max_wait_sim_s) or
                self.max_wait_sim_s < 0):
            raise ValueError('invalid goal dwell hold configuration')

    def update(self, distance_m, now_sim_s):
        """返回是否暂缓选点；超时后不自动判成功，离开半径后复位。"""
        if (not math.isfinite(distance_m) or distance_m < 0 or
                not math.isfinite(now_sim_s)):
            raise ValueError('invalid goal dwell hold measurement')
        if self.max_wait_sim_s == 0 or distance_m > self.radius_m:
            self.entered_sim_s = None
            return False
        if self.entered_sim_s is None or now_sim_s < self.entered_sim_s:
            self.entered_sim_s = now_sim_s
        return now_sim_s - self.entered_sim_s < self.max_wait_sim_s
