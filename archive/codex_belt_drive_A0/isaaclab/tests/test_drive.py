"""Deterministic model and policy-interface unit checks. Run from the project root."""

import sys
import unittest

import numpy as np
import torch

from mt6lab.actuation import Drive
from mt6lab.spec import ACTOR, DT, M, ROOT

sys.path.insert(0, str(ROOT / "scripts"))
from deployment_preview import pack, example


class DriveChecks(unittest.TestCase):
    def setUp(self):
        torch.manual_seed(384)
        self.d = Drive(4, "cpu")
        self.d.action_delay.zero_()
        self.zeros = torch.zeros(4, 6)
        self.ones = torch.ones_like(self.zeros)

    def test_current_foldback_and_peak(self):
        self.d.process(self.ones * 4.0)
        peak = 0.0
        for _ in range(int(2.0 * M["peak_s"] / DT) + 8):
            tau = self.d.tick(self.zeros)
            self.assertTrue((tau.abs() <= self.d.effort + 1.0e-6).all())
            peak = max(peak, float(self.d.current.max()))
        self.assertLessEqual(peak, M["peak_A"] + 1.0e-5)
        self.assertGreater(peak, M["continuous_A"])
        self.assertLessEqual(float(self.d.current.max()), M["continuous_A"] + 1.0e-4)
        self.assertTrue((self.d.voltage < self.d.voc).all())

    def test_command_transport_and_resets(self):
        self.d.action_delay[1] = 2
        self.d.process(self.ones)
        self.assertEqual(self.d.command[1, 0].item(), 0.0)
        self.d.process(self.zeros)
        self.d.process(self.zeros)
        self.assertEqual(self.d.command[1, 0].item(), 1.0)
        self.d.tick(self.zeros)
        self.d.reset([0, 2, 3])
        self.assertGreater(self.d.current[1, 0].item(), 0.0)
        self.assertEqual(self.d.history[:, [0, 2, 3]].abs().sum().item(), 0.0)

    def test_motoring_speed_cap_and_braking(self):
        self.d.process(self.ones)
        speed = self.d.speed.repeat(4, 1)
        self.assertTrue((self.d.tick(speed) <= 0.0).all())
        self.d.process(-self.ones)
        for _ in range(20):
            braking = self.d.tick(speed)
        self.assertTrue((braking < 0.0).all())

    def test_packet_gates(self):
        sample = example()
        x = pack(sample, "Balance")
        self.assertEqual(x.shape, (1, ACTOR))
        self.assertEqual(x.dtype, np.float32)
        self.assertEqual(x[0, 5], -1.0)
        self.assertEqual(x[0, -2], 1.0)
        np.testing.assert_allclose(x[0, 6:26], 0.0, atol=1e-6)
        for key, v in (("age_s", 0.1), ("homed", False), ("gyro_rad_s", [0, 0, float("nan")])):
            with self.assertRaises(ValueError):
                pack({**sample, key: v}, "Balance")


if __name__ == "__main__":
    unittest.main(verbosity=2)
