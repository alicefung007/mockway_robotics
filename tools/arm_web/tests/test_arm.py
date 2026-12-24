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
from controller import Arm, Rejected, LEASE, JOG_TIMEOUT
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
        self.call("pad_off")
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
        self.arm.last_input -= LEASE
        self.arm.tick()
        self.assertFalse(self.bus.enabled)
        self.assertEqual(self.arm.mode, "monitor")
        self.assertIn("心跳超时", self.arm.fault)

    def test_tracking_fault_disables_all_outputs(self):
        self.enable()
        self.bus.positions[2] += 250
        self.arm.worker.start()
        self.assertTrue(self.bus.wait_for(lambda: self.arm.mode == "fault"))
        self.assertIn("跟随误差", self.call("poll")["fault"])
        self.assertFalse(self.bus.enabled)

    def test_lost_feedback_attempts_disable_and_latches(self):
        self.enable()
        self.bus.respond = False
        self.arm.worker.start()
        self.assertTrue(self.bus.wait_for(lambda: self.arm.mode == "fault"))
        s = self.call("poll")
        self.assertFalse(s["fresh"])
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
