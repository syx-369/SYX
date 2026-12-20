"""里程计终点暂缓门禁：有界、可复位、不能代替真值到达。"""

import unittest

from terrain_graph.goal_dwell_hold import GoalDwellHold


class GoalDwellHoldTest(unittest.TestCase):
    def test_bounded_hold_and_reset(self):
        hold = GoalDwellHold(1.5, 4.0)
        self.assertFalse(hold.update(2.0, 10.0))
        self.assertTrue(hold.update(1.49, 11.0))
        self.assertTrue(hold.update(1.48, 14.9))
        self.assertFalse(hold.update(1.48, 15.0))
        self.assertFalse(hold.update(1.48, 16.0))
        self.assertFalse(hold.update(1.6, 16.1))
        self.assertTrue(hold.update(1.4, 17.0))

    def test_disabled(self):
        hold = GoalDwellHold(1.5, 0.0)
        self.assertFalse(hold.update(1.0, 1.0))
        self.assertIsNone(hold.entered_sim_s)


if __name__ == '__main__':
    unittest.main()
