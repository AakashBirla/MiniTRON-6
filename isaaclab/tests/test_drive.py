"""Deterministic model and policy-interface unit checks. No simulator, no learning. Run from the project root."""

import json
import math
import sys
import unittest

import numpy as np
import torch

from mt6lab import spec
from mt6lab.actuation import FILTER, STOP_STIFFNESS, Drive, joint_torque, motor_speed
from mt6lab.spec import ACTOR, D, DT, HIP, KNEE, LIMITS, M, NEUTRAL, ROOT, ROTOR, TYPES, WHEEL

sys.path[:0] = [str(ROOT / "scripts"), str(ROOT / "engineering")]
from deployment_preview import example, joints_from_motors, pack


class DriveChecks(unittest.TestCase):
    def setUp(self):
        torch.manual_seed(384)
        self.d = Drive(4, "cpu")
        self.d.action_delay.zero_()
        self.zeros = torch.zeros(4, 6)
        self.ones = torch.ones_like(self.zeros)
        self.pose = torch.tensor(NEUTRAL).repeat(4, 1)

    def test_current_peak_and_foldback(self):
        self.d.process(self.ones * 4.0)
        peak = torch.zeros(6)
        for _ in range(int(2.0 * M["peak_s"] / DT) + 8):
            tau = self.d.electrical(self.zeros)
            self.assertTrue((tau.abs() <= self.d.effort + 1.0e-6).all())
            peak = torch.maximum(peak, self.d.current.max(0).values)
        self.assertTrue((peak <= self.d.peak + 1.0e-5).all())
        self.assertTrue((peak[HIP + KNEE] > M["continuous_A"]).all())
        # Leg motors fold back to the continuous current. Wheel motors stay far below their heat limit.
        self.assertLessEqual(float(self.d.current[:, HIP + KNEE].max()), M["continuous_A"] + 1.0e-4)
        self.assertGreater(float(self.d.current[:, WHEEL].min()), M["continuous_A"])
        self.assertTrue((self.d.voltage < self.d.voc).all())

    def test_peak_torque_equals_design_effort(self):
        d = Drive(1, "cpu", nominal=True)
        d.process(torch.ones(1, 6))
        for _ in range(20):
            tau = d.electrical(torch.zeros(1, 6))
        np.testing.assert_allclose(tau[0].numpy(), spec.EFFORT, rtol=5e-3)
        for i, kind in enumerate(TYPES):
            c = D["drive"][kind]
            droop = 1 - M["saturation_at_20A"] * (c["peak_A"] / 20) ** 2
            self.assertAlmostEqual(M["kt"] * c["peak_A"] * droop * c["ratio"] * c["efficiency"], c["effort"], delta=2e-3)

    def test_command_transport_and_resets(self):
        last = len(self.d.history) - 1
        self.d.action_delay[1] = last
        self.d.process(self.ones)
        self.assertEqual(self.d.command[1, 0].item(), 0.0 if last else 1.0)
        for _ in range(last):
            self.d.process(self.zeros)
        self.assertEqual(self.d.command[1, 0].item(), 1.0)
        self.d.tick(self.pose, self.zeros)
        self.d.reset([0, 2, 3])
        self.assertGreater(self.d.current[1, 0].item(), 0.0)
        self.assertEqual(self.d.history[:, [0, 2, 3]].abs().sum().item(), 0.0)
        self.assertEqual(self.d.fresh[:, 0].tolist(), [True, False, True, True])

    def test_motoring_speed_cap_and_braking(self):
        self.d.process(self.ones)
        speed = self.d.speed.repeat(4, 1)
        for _ in range(20):
            self.assertTrue((self.d.electrical(speed) <= 0.0).all())
        self.d.process(-self.ones)
        for _ in range(20):
            braking = self.d.electrical(speed)
        self.assertTrue((braking < 0.0).all())

    def test_transmission_map_conserves_power(self):
        rate, torque = torch.randn(4, 6), torch.randn(4, 6)
        np.testing.assert_allclose(
            (motor_speed(rate) * torque).sum(1), (rate * joint_torque(torque)).sum(1), rtol=1e-4, atol=1e-5
        )
        tau = joint_torque(torch.tensor([[1.0, 10.0, 100.0, 2.0, 20.0, 200.0]]))
        self.assertEqual(tau[0].tolist(), [11.0, 10.0, 100.0, 22.0, 20.0, 200.0])
        np.testing.assert_allclose(joints_from_motors(motor_speed(rate)[0]), rate[0], atol=1e-6)

    def test_drag_acts_on_the_shin_angle(self):
        d = Drive(1, "cpu", nominal=True)
        d.rate.zero_(), d.preload.zero_()
        # Hip and knee turn against each other, so the shin keeps its angle and motor B does not turn.
        qd = torch.tensor([[5.0, -5.0, 0.0] * 2])
        tau = d.transmission(torch.zeros(1, 6), self.pose[:1], qd)
        c = D["drive"]["hip"]
        self.assertAlmostEqual(tau[0, 0].item(), -(c["damping"] * 5.0 + c["friction"]), places=5)
        self.assertAlmostEqual(tau[0, 1].item(), 0.0, places=6)

    def test_rotor_coupling_terms(self):
        d = Drive(1, "cpu", nominal=True)
        d.rate.zero_(), d.preload.zero_()
        d.viscous.zero_(), d.coulomb.zero_()
        free = torch.zeros(1, 6)
        d.transmission(free, self.pose[:1], free)
        qd = torch.tensor([[0.2, 0.5, 0.0, 0.0, 0.0, 0.0]])
        tau = d.transmission(free, self.pose[:1], qd)
        self.assertAlmostEqual(tau[0, 0].item(), -ROTOR[1] * FILTER * 0.5 / DT, places=5)
        self.assertAlmostEqual(tau[0, 1].item(), -ROTOR[1] * FILTER * 0.2 / DT, places=5)
        self.assertEqual(spec.ARMATURE, {"hip": 2 * ROTOR[0], "knee": ROTOR[1], "wheel": ROTOR[2]})

    def test_spring_matches_the_shared_geometry(self):
        from generate_mjcf import spring_length

        s, d = D["knee_spring"], Drive(1, "cpu", nominal=True)
        d.viscous.zero_(), d.coulomb.zero_()
        free = spring_length(math.radians(s["free_knee_deg"]))
        for flexion in np.linspace(-LIMITS["knee"][1], -LIMITS["knee"][0], 9):
            e = 1e-6
            arm = (spring_length(flexion + e) - spring_length(flexion - e)) / (2 * e)
            want = max(0.0, s["preload_N"] + s["rate_N_m"] * (spring_length(flexion) - free)) * arm
            hip = min(max(-0.5 + flexion, LIMITS["hip"][0]), LIMITS["hip"][1])
            q = torch.tensor([[hip, -flexion, 0.0] * 2], dtype=torch.float32)
            d.reset(slice(None))
            tau = d.transmission(torch.zeros(1, 6), q, torch.zeros(1, 6))
            self.assertAlmostEqual(d.spring_torque[0, 0].item(), want, places=4)
            self.assertGreater(want, 0.0)  # extension torque is positive on the knee joint
            if d.stop_torque.abs().max() == 0.0:
                self.assertAlmostEqual(tau[0, 1].item(), want, places=4)
                self.assertAlmostEqual(tau[0, 0].item(), 0.0, places=6)  # internal to the leg

    def test_shin_stop(self):
        d = Drive(1, "cpu", nominal=True)
        d.viscous.zero_(), d.coulomb.zero_()
        lo, hi = LIMITS["shin"]
        for shin, sign in ((hi + 0.01, -1.0), (lo - 0.01, 1.0), (0.5 * (lo + hi), 0.0)):
            d.reset(slice(None))
            d.rate.zero_(), d.preload.zero_()
            q = torch.tensor([[0.5, shin - 0.5, 0.0] * 2])
            tau = d.transmission(torch.zeros(1, 6), q, torch.zeros(1, 6))
            for joint in HIP + KNEE:
                self.assertAlmostEqual(tau[0, joint].item(), sign * 0.01 * STOP_STIFFNESS, places=3)

    def test_shin_stop_acts_before_the_limit_is_passed(self):
        d = Drive(1, "cpu", nominal=True)
        d.viscous.zero_(), d.coulomb.zero_()
        lo, hi = LIMITS["shin"]
        rate = 40.0
        # Half a step away from the stop: moving towards it must brake, moving away must stay free.
        for limit, out in ((hi, 1.0), (lo, -1.0)):
            for way in (out, -out):
                d.reset(slice(None))
                q = torch.tensor([[0.5, limit - out * 0.5 * rate * DT - 0.5, 0.0] * 2])
                d.transmission(torch.zeros(1, 6), q, torch.tensor([[0.0, way * rate, 0.0] * 2]))
                want = -out * 0.5 * rate * DT * STOP_STIFFNESS if way == out else 0.0
                for side in range(2):
                    self.assertAlmostEqual(d.stop_torque[0, side].item() / STOP_STIFFNESS, want / STOP_STIFFNESS, places=5)

    def test_backlash_unloads_then_returns(self):
        d = Drive(1, "cpu", nominal=True)
        d.lash.fill_(spec.LASH)
        for _ in range(8):
            d.process(torch.ones(1, 6) * 0.3)
            for _ in range(4):
                d.electrical(torch.zeros(1, 6))
        d.process(-torch.ones(1, 6) * 0.3)
        trace = [d.electrical(torch.zeros(1, 6))[0, 0].item() for _ in range(40)]
        self.assertIn(0.0, trace)
        self.assertLess(trace[-1], 0.0)
        self.assertLess(trace.count(0.0) * DT, 0.02)

    def test_nominal_drive_is_design(self):
        d = Drive(2, "cpu", nominal=True)
        for value, want in (
            (d.gain, 1.0),
            (d.lash, 0.0),
            (d.rate, D["knee_spring"]["rate_N_m"]),
            (d.preload, D["knee_spring"]["preload_N"]),
            (d.voc, D["battery"]["nominal_V"]),
            (d.resistance, M["resistance"]),
        ):
            np.testing.assert_allclose(value, want, rtol=1e-6)

    def test_randomization_covers_every_range(self):
        d = Drive(4096, "cpu")
        for value, nominal, limits in (
            (d.gain, 1.0, spec.DR["motor_gain"]),
            (d.rate, D["knee_spring"]["rate_N_m"], spec.DR["spring_rate_scale"]),
            (d.preload, D["knee_spring"]["preload_N"], spec.DR["spring_preload_scale"]),
            (d.resistance, M["resistance"], spec.DR["motor_resistance_scale"]),
            (d.battery_resistance, D["battery"]["resistance"], spec.DR["battery_resistance_scale"]),
            (d.lash, spec.LASH, spec.DR["lash_scale"]),
            (d.voc, 1.0, [D["battery"]["min_V"], D["battery"]["max_V"]]),
        ):
            lo, hi = (nominal * x for x in limits)
            span = hi - lo
            self.assertGreaterEqual(value.min().item(), lo - 1e-3 * hi)
            self.assertLessEqual(value.max().item(), hi + 1e-3 * hi)
            self.assertLess(value.min().item(), lo + 0.02 * span)
            self.assertGreater(value.max().item(), hi - 0.02 * span)


class SpecChecks(unittest.TestCase):
    def test_heights_follow_the_design(self):
        from common import cfg, fk

        for pose, z in (("stand", spec.STAND), ("crouch", spec.LOW), ("extend", spec.HIGH)):
            self.assertAlmostEqual(fk(pose, grounded=True)["base_link"][1][2], z, places=9)
        self.assertEqual(cfg["geometry"]["wheel_radius"], spec.R)

    def test_every_pose_is_inside_the_limits(self):
        for hip, knee, _ in D["poses"].values():
            for value, name in ((hip, "hip"), (knee, "knee"), (hip + knee, "shin")):
                self.assertTrue(LIMITS[name][0] < value < LIMITS[name][1], (name, value))

    def test_legal_poses_keep_wheels_off_the_body(self):
        """Self collision is off in the simulator, so the limits themselves must prevent it."""
        from common import fk
        from geometry import collision

        shapes = [(at, dim) for kind, at, dim in collision("base_link") if kind == "cylinder" and at[1] > 0]
        gap = 1.0
        for hip in np.linspace(*LIMITS["hip"], 25):
            for knee in np.linspace(*LIMITS["knee"], 25):
                if LIMITS["shin"][0] <= hip + knee <= LIMITS["shin"][1]:
                    c = fk([hip, knee, 0.0])["left_wheel"][1]
                    for at, dim in shapes:
                        gap = min(gap, math.hypot(c[0] - at[0], c[2] - at[2]) - spec.R - dim[0])
        self.assertGreater(gap, 0.002)

    def test_stages_cover_all_tasks(self):
        self.assertEqual(sorted(spec.STAGES), list(range(1, 12)))
        used = {t for s in spec.STAGES.values() for t in s.tasks} | set(spec.OPTIONAL)
        self.assertEqual(used, set(spec.TASKS))
        self.assertTrue(all(s.warm is None or s.warm < n for n, s in spec.STAGES.items()))
        self.assertEqual(spec.RESEARCH, {"FrontFlip", "BackFlip"})


class PacketChecks(unittest.TestCase):
    def test_packet_gates(self):
        sample = example()
        x = pack(sample, "Balance")
        self.assertEqual(x.shape, (1, ACTOR))
        self.assertEqual(x.dtype, np.float32)
        self.assertEqual(x[0, 5], -1.0)
        self.assertEqual(x[0, -2], 1.0)
        np.testing.assert_allclose(x[0, 6:26], 0.0, atol=1e-6)
        shin = [1.2, -0.3, 0.0] * 2  # legal hip, legal knee, illegal sum
        for key, v in (
            ("age_s", 0.1),
            ("homed", False),
            ("gyro_rad_s", [0, 0, float("nan")]),
            ("q_rad", shin),
        ):
            with self.assertRaises(ValueError):
                pack({**sample, key: v}, "Balance")

    def test_example_is_serializable(self):
        json.dumps(example())


if __name__ == "__main__":
    unittest.main(verbosity=2)
