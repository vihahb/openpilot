import itertools
import unittest

from tools.car_porting.k3_curve_study import RightBendStudy, simulate


class TestRightBendStudy(unittest.TestCase):
  def test_reset_on_inappropriate_inputs(self):
    for speed, curvature, left, right, confidence, inhibited in (
      (39, 0.006, -2., 1.5, 0.95, False), (61, 0.006, -2., 1.5, 0.95, False),
      (50, -0.006, -2., 1.5, 0.95, False), (50, 0., -2., 1.5, 0.95, False),
      (50, 0.006, -2., 1.5, 0.78, False), (50, 0.006, -2., 1.5, 0.95, True),
      (50, 0.006, -1.2, 1.2, 0.95, False), (50, 0.006, -3., 2., 0.95, False),
      (50, 0.006, -2., float('nan'), 0.95, False),
    ):
      study = RightBendStudy()
      self.assertLess(study.update(50 / 3.6, 0.006, -2., 1.5, 0.95, False), 0.006)
      self.assertEqual(study.update(speed / 3.6, curvature, left, right, confidence, inhibited), curvature)
      self.assertFalse(study.history)
      self.assertEqual(study.trim, 0.)

  def test_no_fixed_offset_or_turn_reversal(self):
    for kph in (40, 50, 60):
      study = RightBendStudy()
      speed = kph / 3.6
      for _ in range(200):
        self.assertAlmostEqual(study.update(speed, 0.005, -1.75, 1.75, 0.98, False), 0.005)
      for target in [0.004, 0.008, 0.015, 0.002] * 100:
        candidate = study.update(speed, target, -2., 1.5, 0.98, False)
        self.assertLessEqual(candidate, target)
        self.assertGreaterEqual(candidate, target * 0.90 - 1e-9)
        self.assertLessEqual((target - candidate) * speed**2, 0.15 + 1e-9)

  def test_synthetic_right_turns(self):
    for kph, radius, delay, bias in itertools.product((40, 50, 60), (130., 220.), (0.26, 0.30), (0., 0.30)):
      with self.subTest(speed=kph, radius=radius, delay=delay, bias=bias):
        base = simulate(kph, radius, delay, bias, False)
        trial = simulate(kph, radius, delay, bias, True)
        self.assertLessEqual(trial[0], base[0])
        self.assertLess(trial[1], base[1])
        self.assertLess(trial[2] - base[2], 0.01)
