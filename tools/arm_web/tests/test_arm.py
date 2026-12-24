"""Offline controller and protocol tests. No physical port is enumerated or opened."""
import contextlib
import io
from pathlib import Path
import sys
import time
import unittest
from unittest.mock import patch

import numpy as np

HERE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(HERE), str(HERE.parent / "motor_gui/tests")]
from controller import Arm, Rejected, TrackingError, TorqueLimitError, LEASE, JOG_TIMEOUT
from joycon import Keys, TIMEOUT, decode
from dm_motor_driver import DMMotor
from slcan_adapter import decode_frame
from test_slcan import FakeCanable


J3_ALIGNED = 38013


class ArmTests(unittest.TestCase):
    def setUp(self):
        self.arm = Arm()
        self.stack = contextlib.ExitStack()
        self.addCleanup(self.stack.close)
        self.stack.enter_context(contextlib.redirect_stdout(io.StringIO()))
        self.addCleanup(self.arm.close)
        self.state = self.arm.handle(dict(op="poll", client="one"))
        self.seq = 0

    def call(self, op, client="one", **args):
        self.seq += 1
        msg = dict(client=client, op=op, seq=self.seq, epoch=self.state["epoch"], at=self.state["at"])
        msg.update(args)
        self.state = self.arm.handle(msg)
        return self.state

    def connect(self, enabled=()):
        self.bus = self.stack.enter_context(FakeCanable())
        self.bus.positions.update(enumerate([33584, 34343, J3_ALIGNED, 31057, 33049, 59215], 1))
        self.bus.enabled.update(enabled)
        with patch("controller.ports", return_value=[{"port": self.bus.port}]):
            state = self.call("connect", port=self.bus.port, bitrate=1000000)
        self.assertEqual(state["mode"], "monitor", state["fault"])
        return state

    def frames(self):
        return [decode_frame(cmd) for cmd in self.bus.commands if cmd.startswith(b't')]

    def enable(self):
        self.connect()
        state = self.call("enable", confirmed=True)
        self.assertEqual(state["mode"], "active", state["fault"])
        self.assertEqual(self.bus.enabled, {1, 2, 3, 4, 5})

    def pad(self, buttons=0, triggers=0, hat=8):
        raw = bytes([0x3f, buttons, triggers, hat]) + b'\x00\x80' * 4
        self.arm.pad.report(raw, time.monotonic())

    def test_joycon_decoding(self):
        self.assertEqual(decode(bytes.fromhex("3f0000080080008000800080")), Keys())
        self.assertEqual(decode(bytes.fromhex("3f0181060080008000800080")),
                         Keys("↑", left=True, zl=True, minus=True))
        self.assertEqual(decode(bytes.fromhex("3000000000840008c000000000")),
                         Keys("↑", right=True, zl=True))
        self.assertIsNone(decode(b'\x3f\x00'))
        self.assertIsNone(decode(bytes(13)))

    def test_pad_requires_neutral_then_trigger_then_stick(self):
        with self.assertRaises(Rejected):
            self.call("pad_on", axis=0, value=5)
        self.pad(triggers=128)
        with self.assertRaises(Rejected):
            self.call("pad_on", axis=0, value=5)
        self.pad()
        self.call("pad_on", axis=0, value=5)
        self.pad(buttons=8)
        self.pad(buttons=8)
        self.pad(hat=6)
        self.pad(triggers=128, hat=6)
        self.arm.tick()
        self.assertIsNone(self.arm.jog)
        self.assertEqual(self.call("pad_beat")["pad"]["axis"], 1)
        self.pad()
        self.pad(triggers=128)
        self.pad(triggers=128, hat=6)
        before = self.arm.q.copy()
        self.arm.last_tick -= .04
        self.arm.tick()
        self.assertEqual(np.flatnonzero(self.arm.q - before).tolist(), [1])
        self.assertGreater(self.arm.q[1], before[1])
        self.pad(triggers=128, hat=2)
        self.arm.tick()
        self.assertLess(self.arm.jog[1], 0)
        self.pad(triggers=128)
        self.arm.tick()
        self.assertIsNone(self.arm.jog)
        self.pad(hat=6)
        self.arm.tick()
        self.assertIsNone(self.arm.jog)

    def test_pad_exclusive_and_lease(self):
        self.pad()
        self.call("pad_on", axis=4, value=15)
        for op in ["jog", "pose", "hold", "connect", "reset"]:
            with self.assertRaises(Rejected):
                self.call(op, axis=1, value=1)
        with self.assertRaises(Rejected):
            self.call("pad_beat", client="other")
        self.arm.last_input -= LEASE
        self.arm.tick()
        self.assertFalse(self.call("poll")["pad"]["active"])
        self.assertIsNone(self.arm.jog)

    def test_pad_disconnect_and_stale_reports_latch_stop(self):
        self.pad()
        self.call("pad_on", axis=0, value=5)
        self.arm.pad.last -= TIMEOUT
        self.pad()  # Even a reconnect before the next tick must cancel control.
        self.arm.tick()
        self.assertFalse(self.call("poll")["pad"]["active"])
        self.call("pad_on", axis=0, value=5)
        self.arm.pad.offline()
        self.arm.tick()
        self.assertFalse(self.call("poll")["pad"]["active"])
        self.assertIsNone(self.arm.jog)

    def test_pad_never_arms_and_minus_disables_only_owned_axes(self):
        self.connect()
        self.pad()
        with self.assertRaises(Rejected):
            self.call("pad_on", axis=0, value=1)
        self.assertFalse(self.bus.enabled)
        self.call("enable", confirmed=True)
        self.pad()
        for axis, value in [(5, 1), (4, 15), (-1, 1), (3, True)]:
            with self.assertRaises(Rejected):
                self.call("pad_on", axis=axis, value=value)
        self.call("pad_on", axis=4, value=3)
        self.pad(buttons=8)
        self.pad()
        self.pad(triggers=128)
        self.pad(triggers=128, hat=6)
        self.arm.last_tick -= .04
        self.arm.tick()
        self.assertEqual(self.arm.jog[0], 0)  # Skip J6, wrap to J1.
        position = [f for mid, f in self.frames() if mid == 1][-1]
        self.assertGreater(int.from_bytes(position[:2], "big"), 33584)
        self.pad(triggers=1)
        self.pad()
        self.arm.tick()
        self.assertFalse(self.bus.enabled)
        self.assertEqual(self.arm.mode, "monitor")
        self.assertNotIn(6, {mid for mid, _ in self.frames()})

    def test_pad_loss_disables_and_explicit_exit_keeps_target(self):
        self.enable()
        self.pad()
        self.call("pad_on", axis=0, value=1)
        self.pad(triggers=128)
        self.pad(triggers=128, hat=2)
        self.arm.last_tick -= .04
        self.arm.tick()
        target = self.arm.target.copy()
        report = self.call("pad_off")["jog"]
        self.assertEqual((report["source"], report["status"]), ("pad", "pad_off"))
        self.assertAlmostEqual(report["target"], np.rad2deg(target[0]))
        self.assertIsNone(self.arm.jog)
        np.testing.assert_array_equal(self.arm.target, target)
        self.pad()
        self.call("pad_on", axis=0, value=1)
        self.arm.pad.last -= TIMEOUT
        self.arm.tick()
        self.assertFalse(self.bus.enabled)
        self.assertEqual(self.arm.mode, "monitor")

    def test_startup_and_simulation(self):
        self.assertEqual(self.state["mode"], "sim")
        self.assertIsNone(self.arm.adapter)
        initial = self.state["transforms"][6]
        self.call("pose", axis=4, value=-180)
        self.assertAlmostEqual(self.arm.q[4], -2.608)
        self.assertNotEqual(self.state["transforms"][6], initial)
        self.call("jog", axis=0, value=30)
        self.arm.last_tick -= .04
        self.arm.tick()
        self.assertGreater(self.arm.q[0], 0)
        self.assertIsNone(self.call("poll")["jog"])
        self.call("stop")
        self.assertIsNone(self.arm.jog)
        self.assertEqual(self.call("reset")["transforms"][6], initial)

    def test_invalid_inputs_and_ports(self):
        with patch("controller.ports", return_value=[]), self.assertRaises(Rejected):
            self.call("connect", port="/tmp/unlisted", bitrate=1000000)
        for axis, value in [(-1, 1), (5, 31), (True, 1), (2, float('nan')), (3, "1"), (1, None)]:
            with self.assertRaises(Rejected):
                self.call("jog", axis=axis, value=value)
        self.assertIsNone(self.arm.jog)

    def test_observe_does_not_own_or_disable_external_motor(self):
        s = self.connect(enabled=[2])
        self.assertTrue(s["motors"][1]["enabled"])
        self.assertEqual(s["motors"][1]["mos"], 25)
        self.assertEqual(s["motors"][1]["rotor"], 26)
        self.assertFalse(s["writable"][5])
        np.testing.assert_allclose(s["angle"], 0, atol=1e-8)
        with self.assertRaises(Rejected):
            self.call("enable")
        with self.assertRaises(Rejected):
            self.call("jog", axis=1, value=1)
        self.call("stop")
        self.call("disconnect")
        self.assertEqual({mid for mid, _ in self.frames()}, {0x7ff})
        self.assertEqual(self.bus.enabled, {2})

    def test_j3_mapping_readonly_and_session(self):
        self.enable()
        self.assertFalse(self.call("poll", client="other")["owned"])
        for params in (dict(client="other"), dict(axis=5), dict(value=6), dict(at=0)):
            with self.assertRaises(Rejected):
                self.call("jog", **(dict(axis=2, value=3) | params))
        with self.assertRaises(Rejected):
            self.call("pose", axis=0, value=30)
        self.call("jog", axis=2, value=5)
        self.arm.last_tick -= .04
        self.arm.tick()
        self.call("hold")
        self.call("jog", seq=self.seq - 1, axis=2, value=5)
        self.assertIsNone(self.arm.jog)
        last = [frame for mid, frame in self.frames() if mid == 3][-1]
        self.assertLess(int.from_bytes(last[:2], "big"), J3_ALIGNED)
        self.assertGreater(int.from_bytes(last[:2], "big"), J3_ALIGNED - 17)
        epoch = self.state["epoch"]
        self.assertEqual(self.call("stop", client="other")["mode"], "monitor")
        with self.assertRaises(Rejected):
            self.call("jog", axis=2, value=3, epoch=epoch)
        self.assertFalse(self.bus.enabled)
        self.assertNotIn(6, {mid for mid, _ in self.frames()})
        self.assertEqual(len([f for _, f in self.frames() if f == DMMotor.CMD_DISABLE]), 5)

    def test_jog_report_matches_position_frames_for_all_outputs(self):
        self.enable()
        self.assertIsNone(self.state["jog"])
        for i in range(5):
            for sign in (-1, 1):
                with self.subTest(axis=i, sign=sign):
                    first = self.call("jog", axis=i, value=sign * 5)["jog"]
                    self.assertEqual((first["axis"], first["source"], first["cycles"]), (i, "web", 0))
                    for _ in range(2):
                        self.arm.last_tick -= .04
                        self.arm.tick()
                        live = self.call("jog", axis=i, value=sign * 5)["jog"]
                    self.assertEqual(first["cycles"], 0)
                    self.assertEqual(live["id"], first["id"])
                    self.assertEqual((live["status"], live["cycles"]), ("running", 2))
                    self.assertAlmostEqual(live["speed"], sign * 5)
                    self.assertGreater(sign * (live["target"] - first["start_target"]), .35)
                    self.assertEqual(live["angle"], first["start_angle"])  # fixed PTY feedback
                    self.assertAlmostEqual(live["error"], live["target"] - live["angle"])
                    data = [frame for mid, frame in self.frames() if mid == i + 1][-1]
                    change = int.from_bytes(data[:2], "big") - self.bus.positions[i + 1]
                    self.assertAlmostEqual(live["target"], self.arm.direction[i] *
                                           np.rad2deg(change * 25 / 65535), delta=.022)
                    done = self.call("hold")["jog"]
                    self.assertEqual(done, dict(live, status="hold"))
                    self.assertEqual(self.call("hold")["jog"], done)
        self.assertNotIn(6, {mid for mid, _ in self.frames()})

    def test_short_press_and_rejected_input_do_not_fake_motion(self):
        self.enable()
        self.call("jog", axis=1, value=3)
        tap = self.call("hold")["jog"]
        self.assertEqual(tap["cycles"], 0)
        self.assertEqual(tap["target"], tap["start_target"])
        with self.assertRaises(Rejected):
            self.call("jog", axis=5, value=3)
        self.assertEqual(self.call("poll")["jog"], tap)
        new = self.call("jog", axis=1, value=3)["jog"]
        self.assertGreater(new["id"], tap["id"])
        self.arm.last_tick -= .04
        self.arm.tick()
        stopped = self.call("stop")["jog"]
        self.assertEqual(stopped["status"], "stop")
        self.assertGreater(stopped["target"], stopped["angle"])
        self.assertEqual(self.call("poll", client="other")["jog"], stopped)
        self.assertIsNone(self.call("disconnect")["jog"])

    def test_j3_previous_turn_blocks_enable(self):
        self.connect()
        self.bus.positions[3] = 21547
        state = self.call("enable", confirmed=True)
        self.assertAlmostEqual(state["angle"][2], 359.896, places=3)
        self.assertIn("J3 超出 URDF 限位", state["fault"])
        self.assertFalse(self.bus.enabled)
        self.assertEqual({mid for mid, _ in self.frames()}, {0x7ff})

    def test_multiturn_j5_limits_block_enable(self):
        self.connect()
        self.bus.positions[5] = 25296
        self.call("enable", confirmed=True)
        self.assertIn("J5", self.state["fault"])
        self.assertFalse(self.bus.enabled)
        self.assertEqual({mid for mid, _ in self.frames()}, {0x7ff})

    def test_watchdog_without_browser(self):
        self.enable()
        self.call("jog", axis=1, value=1)
        self.arm.last_input -= JOG_TIMEOUT + .01
        self.arm.tick()
        self.assertIsNone(self.arm.jog)
        self.assertTrue(self.bus.enabled)
        report = self.call("poll")["jog"]
        self.assertEqual(report["status"], "timeout")
        self.arm.last_input -= LEASE
        self.arm.tick()
        self.assertFalse(self.bus.enabled)
        self.assertEqual(self.arm.mode, "monitor")
        self.assertIn("心跳超时", self.arm.fault)
        self.assertEqual(self.call("poll")["jog"], report)

    def test_ten_degree_tracking_boundary_on_all_outputs(self):
        self.enable()
        self.assertEqual(self.state["tracking_limit_deg"], 10)
        for i in range(5):
            for sign in (-1, 1):
                with self.subTest(axis=i, sign=sign):
                    self.arm.target[i] = sign * np.deg2rad(10)
                    self.arm.check()
                    self.arm.target[i] = sign * np.deg2rad(10.01)
                    with self.assertRaisesRegex(TrackingError, f"J{i+1} 跟随误差超过 10°"):
                        self.arm.check()
                    self.arm.target[i] = 0

    def test_jog_cannot_send_first_step_past_tracking_limit(self):
        self.enable()
        self.call("jog", axis=0, value=5)
        for _ in range(50):
            self.arm.advance(.04)
        self.assertAlmostEqual(self.arm.jog_snapshot()["error"], 10)
        self.assertFalse(self.arm.jog_snapshot()["tracking_exceeded"])
        self.arm.drive(0)
        before = self.frames()
        with self.assertRaises(TrackingError) as ctx:
            self.arm.drive(.04)
        self.assertTrue(ctx.exception.pending)
        self.assertEqual(self.frames(), before)

    def test_total_torque_blocks_enable_before_any_drive_command(self):
        self.connect()
        # J4 has a small negative feedback velocity, so damping adds to gravity.
        self.assertLess(self.arm.v[3], 0)
        with patch.object(self.arm, "gravity", return_value=np.array([0, 0, 0, 2.999, 0, 0])):
            state = self.call("enable", confirmed=True)
        self.assertEqual(state["mode"], "fault")
        self.assertIn("J4 估算总力矩", state["fault"])
        self.assertGreater(state["last_tracking_fault"]["estimate"], 3)
        self.assertEqual({mid for mid, _ in self.frames()}, {0x7ff})
        self.assertFalse(self.bus.enabled)

    def test_j2_lift_preflight_rejects_entire_round_and_disables(self):
        self.connect()
        # Fixed feedback at the observed near-horizontal, unloaded pose.
        self.bus.positions.update(enumerate([33046, 30867, 38087, 30990, 36579, 59330], 1))
        self.call("enable", confirmed=True)
        self.assertEqual(self.arm.mode, "active")
        self.assertAlmostEqual(self.arm.last_feedforward[1], 4.93234, places=4)
        self.arm.target[1] = self.arm.q[1] + np.deg2rad(4.123)
        self.arm.drive(0)  # The old tracking threshold no longer trips.
        self.arm.target[1] = self.arm.q[1] + np.deg2rad(5.75)
        self.arm.drive(0)
        self.call("jog", axis=1, value=5)
        before = len(self.frames())
        self.arm.last_tick -= .04
        self.arm.worker.start()
        self.assertTrue(self.bus.wait_for(lambda: self.arm.mode == "fault"))
        state = self.call("poll")
        self.assertIn("J2 估算总力矩", state["fault"])
        record = state["last_tracking_fault"]
        self.assertEqual(record["kind"], "torque")
        self.assertTrue(record["pending"])
        self.assertLess(record["error"], 10)
        self.assertGreater(record["estimate"], 9)
        self.assertEqual(record["limit"], 9)
        self.assertAlmostEqual(record["estimate"], record["proposed_feedforward"]
                               + 40 * np.deg2rad(record["error"]) - np.deg2rad(record["velocity"]))
        self.assertFalse(self.bus.enabled)
        self.assertEqual([(mid, data) for mid, data in self.frames()[before:] if mid != 0x7ff],
                         [(i, DMMotor.CMD_DISABLE) for i in range(1, 6)])
        self.assertEqual(self.call("disconnect")["last_tracking_fault"], record)

    def test_total_torque_uses_joint_sign_damping_and_wrist_limits(self):
        self.enable()
        a = self.arm
        with patch.object(a, "gravity", return_value=np.array([0, 0, -3., 0, 0, 0])):
            target = a.q.copy()
            target[2] -= .145
            a.v[2] = .3
            with self.assertRaises(TorqueLimitError) as ctx:
                a.setpoints(target)
            self.assertAlmostEqual(ctx.exception.estimate, -9.1)
            a.v[2] = -.3
            _, ff = a.setpoints(target)
            self.assertAlmostEqual(ff[2], 3.)  # J3 reversed, PD applied by the drive only.
            for i in (3, 4):
                for sign in (-1, 1):
                    target = a.q.copy()
                    target[i] += sign * np.deg2rad(9)
                    with self.assertRaises(TorqueLimitError) as ctx:
                        a.setpoints(target)
                    self.assertEqual(ctx.exception.axis, i)
                    self.assertEqual(ctx.exception.limit, 3)

    def test_tracking_fault_disables_all_outputs(self):
        self.enable()
        self.assertIsNone(self.state["last_tracking_fault"])
        self.call("jog", axis=1, value=-1)
        self.bus.positions[2] += 500
        self.arm.worker.start()
        self.assertTrue(self.bus.wait_for(lambda: self.arm.mode == "fault"))
        self.assertIn("跟随误差超过 10°", self.call("poll")["fault"])
        report = self.state["jog"]
        self.assertEqual(report["status"], "fault")
        self.assertLess(report["error"], -10)
        self.assertAlmostEqual(report["angle"], self.state["angle"][1])
        self.assertFalse(self.bus.enabled)
        fault = self.state["last_tracking_fault"]
        self.assertEqual(fault["kind"], "tracking")
        self.assertFalse(fault["pending"])
        self.assertEqual(fault["axis"], 1)
        self.assertEqual(fault["jog"], report)
        self.assertAlmostEqual(fault["target"], report["target"])
        self.assertAlmostEqual(fault["error"], report["error"])
        self.assertAlmostEqual(fault["torque"], self.state["torque"][1])
        self.assertEqual(fault["timestamp"], self.arm.states[1].timestamp)
        reset = self.call("disconnect")
        self.assertEqual(reset["mode"], "sim")
        self.assertEqual(reset["fault"], "")
        self.assertIsNone(reset["jog"])
        self.assertEqual(reset["last_tracking_fault"], fault)
        self.assertEqual(self.call("reset")["last_tracking_fault"], fault)

    def test_tracking_fault_uses_drifting_axis_and_previous_command(self):
        self.connect()
        self.bus.positions[2] -= 2500
        self.call("enable", confirmed=True)
        ff = self.arm.gravity()[1] * self.arm.trim[1]
        self.assertGreater(ff, 1)
        self.call("jog", axis=2, value=3)
        self.bus.positions[2] -= 500
        self.arm.worker.start()
        self.assertTrue(self.bus.wait_for(lambda: self.arm.mode == "fault"))
        fault = self.call("poll")["last_tracking_fault"]
        self.assertEqual(fault["axis"], 1)
        self.assertEqual(fault["jog"]["axis"], 2)
        self.assertAlmostEqual(fault["feedforward"], ff)
        self.assertGreater(fault["error"], 10)
        self.assertFalse(self.bus.enabled)

    def test_lost_feedback_attempts_disable_and_latches(self):
        self.enable()
        self.bus.respond = False
        self.arm.worker.start()
        self.assertTrue(self.bus.wait_for(lambda: self.arm.mode == "fault"))
        s = self.call("poll")
        self.assertFalse(s["fresh"])
        self.assertIsNone(s["last_tracking_fault"])
        self.assertIn("失能未确认", s["fault"])
        self.assertEqual({mid for mid, data in self.frames() if data == DMMotor.CMD_DISABLE},
                         {1, 2, 3, 4, 5})
        with self.assertRaises(Rejected):
            self.call("enable", confirmed=True)

    def test_close_releases_all_drives_and_adapter(self):
        self.enable()
        self.arm.worker.start()
        self.arm.close()
        self.assertFalse(self.bus.enabled)
        self.assertIsNone(self.arm.adapter.serial)


if __name__ == "__main__":
    unittest.main()
