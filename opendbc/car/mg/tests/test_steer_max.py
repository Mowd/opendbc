import unittest

import numpy as np

from opendbc.car.mg.values import CAR, CarControllerParams
from opendbc.car.structs import CarParams
import opendbc.safety.tests.test_mg as safety_test_mg


class TestSteerMax(unittest.TestCase):
  def setUp(self):
    CP = CarParams(carFingerprint=CAR.MG_HS)
    self.speeds, self.torques = CarControllerParams(CP).STEER_MAX_LOOKUP
    self.safety_speeds, self.safety_torques = safety_test_mg.TestMGNonEVSafety.MAX_TORQUE_LOOKUP

  def test_low_speed_steer_max_matches_safety(self):
    self.assertTrue(np.allclose(self.speeds, self.safety_speeds, atol=0.01))
    self.assertEqual(list(self.torques), list(self.safety_torques))

  def test_steer_max_never_above_safety(self):
    for v in np.arange(0, 10, 0.05):
      # safety allows the limit at the highest recent speed plus 1 m/s, the carcontroller uses the current speed
      self.assertLessEqual(round(float(np.interp(v, self.speeds, self.torques))),
                           int(np.interp(v + 1, self.safety_speeds, self.safety_torques) + 1))


if __name__ == "__main__":
  unittest.main()
