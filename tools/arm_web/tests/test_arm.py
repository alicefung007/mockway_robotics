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
        self.assertEqual(tuple(self.state["jog_speeds"]), (5, 10, 20))
        self.pad()
        with self.assertRaises(Rejected):
            self.call("pad_on", axis=0, value=20)
        self.assertFalse(self.bus.enabled)
        self.call("enable", confirmed=True)
        self.pad()
        for axis, value in [(5, 20), (4, 3), (4, 15), (4, 30), (-1, 5), (3, True)]:
            with self.assertRaises(Rejected):
                self.call("pad_on", axis=axis, value=value)
        self.call("pad_on", axis=4, value=10)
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

    def test_pad_uses_web_presets_and_releasing_zl_holds_target(self):
        self.enable()
        for speed in self.state["jog_speeds"]:
            with self.subTest(speed=speed):
                self.pad()
                self.call("pad_on", axis=1, value=speed)
                self.pad(triggers=128)
                for hat, direction in [(6, 1), (2, -1)]:
                    self.pad(triggers=128, hat=hat)
                    self.arm.expire(time.monotonic())
                    before = self.arm.target[1]
                    self.arm.drive(.04)
                    self.assertAlmostEqual(np.rad2deg(self.arm.target[1] - before),
                                           direction * speed * .04)
                self.pad(hat=2)  # Stick still deflected, ZL released.
                self.arm.expire(time.monotonic())
                target = self.arm.target.copy()
                self.arm.drive(.04)
                np.testing.assert_array_equal(self.arm.target, target)
                self.assertEqual(self.call("pad_off")["jog"]["status"], "hold")

    def test_pad_loss_disables_and_explicit_exit_keeps_target(self):
        self.enable()
        self.pad()
        self.call("pad_on", axis=0, value=20)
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
        self.call("pad_on", axis=0, value=20)
        self.arm.pad.last -= TIMEOUT
        self.arm.tick()
        self.assertFalse(self.bus.enabled)
        self.assertEqual(self.arm.mode, "monitor")

    def test_startup_and_simulation(self):
        self.assertEqual(self.state["mode"], "sim")
        self.assertEqual(tuple(self.state["jog_speeds"]), (5, 15, 30))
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

    def test_record_sim_exclusive_replay_once_and_keep_last_valid_clip(self):
        start = self.arm.q.copy()
        self.assertEqual(self.call("record")["motion"]["phase"], "recording")
        for op in ("record_end", "pose", "hold", "pad_on", "reset", "replay"):
            with self.subTest(op=op), self.assertRaises(Rejected):
                self.call(op, client="other", axis=1, value=5)
        self.call("pose", axis=0, value=25)
        self.arm.tick()
        self.call("pose", axis=5, value=10)
        end = self.arm.q.copy()
        self.assertTrue(self.call("record_end")["motion"]["ready"])
        clip = self.arm.clip
        self.call("record")
        self.assertIn("未录到", self.call("record_end")["motion"]["message"])
        self.assertIs(self.arm.clip, clip)
        self.assertEqual(self.call("replay")["motion"]["phase"], "playing")
        np.testing.assert_allclose(self.arm.q, start)
        for op in ("jog", "pose", "hold", "pad_on", "reset", "record", "replay", "connect"):
            with self.subTest(op=op), self.assertRaises(Rejected):
                self.call(op, axis=1, value=5)
        with self.assertRaises(Rejected):
            self.call("replay_beat", client="other")
        self.call("replay_beat")
        self.arm.last_tick -= .04
        self.arm.tick()
        np.testing.assert_allclose(self.arm.q, end)
        self.assertIsNone(self.arm.playback)
        self.arm.tick()
        np.testing.assert_allclose(self.arm.q, end)
        self.call("poll")
        self.call("replay")
        self.call("stop", client="other")
        self.assertIsNone(self.arm.playback)
        self.connect()
        self.assertFalse(self.state["motion"]["ready"])
        self.call("disconnect")
        self.assertIs(self.arm.clip, clip)

    def record_monitor_move(self):
        self.connect()
        self.call("record")
        self.call("record_beat")
        self.bus.positions[1] += 72
        self.bus.positions[6] += 24
        self.arm.updated -= .1
        self.arm.tick()
        self.assertTrue(self.call("record_end")["motion"]["ready"])
        self.assertFalse(self.bus.enabled)
        self.assertEqual({mid for mid, _ in self.frames()}, {0x7ff})
        with self.assertRaises(Rejected):
            self.call("replay", confirmed=True, route="rewind")
        self.call("enable", confirmed=True)
        self.assertEqual(self.state["motion"]["route"], "rewind")

    def test_real_rewind_and_forward_with_fake_encoder_following(self):
        self.record_monitor_move()
        for args in (dict(confirmed=False), dict(client="other"), dict(route="forward"),
                     dict(at=time.monotonic() - JOG_TIMEOUT - .01)):
            with self.subTest(args=args), self.assertRaises(Rejected):
                self.call("replay", **(dict(confirmed=True, route="rewind") | args))
        state = self.call("replay", confirmed=True, route="rewind")
        self.assertEqual(state["motion"]["phase"], "rewinding")
        old_epoch = state["epoch"]
        start = self.arm.clip.poses[0][0]
        targets = [self.arm.target[0]]
        phases = []
        for _ in range(20):
            self.call("replay_beat")
            phases.append(self.arm.playback.phase)
            self.arm.last_tick -= .04
            self.arm.tick()
            targets.append(self.arm.target[0])
            self.bus.positions[1] = 33584 + round((targets[-1] - start) * 65535 / 25)
            if not self.arm.playback:
                break
        self.assertIsNone(self.arm.playback)
        self.assertIn("settling", phases)
        self.assertIn("playing", phases)
        self.assertAlmostEqual(min(targets), start)
        self.assertAlmostEqual(targets[-1], targets[0])
        self.assertEqual(self.arm.mode, "active")
        self.assertNotIn(6, {mid for mid, _ in self.frames()})
        with self.assertRaises(Rejected):
            self.call("replay_beat", epoch=old_epoch)
        self.call("poll")
        self.call("disconnect")
        self.assertIsNone(self.arm.real_clip)

    def test_real_replay_refuses_misalignment_and_cannot_resume_after_timeout(self):
        self.record_monitor_move()
        self.bus.positions[2] += 80
        self.arm.drive(0)
        self.assertIsNone(self.call("poll")["motion"]["route"])
        with self.assertRaises(Rejected):
            self.call("replay", confirmed=True, route="rewind")
        self.bus.positions[2] -= 80
        self.arm.drive(0)
        self.call("replay", confirmed=True, route="rewind")
        last_input = self.arm.last_input
        with self.assertRaises(Rejected):
            self.call("replay_beat", at=time.monotonic() - JOG_TIMEOUT - .01)
        self.assertEqual(self.arm.last_input, last_input)
        self.arm.last_input -= JOG_TIMEOUT + .01
        before = self.arm.target.copy()
        self.arm.tick()
        self.assertIsNone(self.arm.playback)
        np.testing.assert_array_equal(self.arm.target, before)
        with self.assertRaises(Rejected):
            self.call("replay_beat")
        self.arm.last_input -= LEASE
        self.arm.tick()
        self.assertFalse(self.bus.enabled)

    def test_replay_never_advances_if_feedback_stays_at_end(self):
        self.record_monitor_move()
        self.call("replay", confirmed=True, route="rewind")
        player = self.arm.playback
        player.step(player.turn, self.arm.q, self.arm.v)
        self.assertEqual(player.phase, "settling")
        player.wait = 1.99
        self.arm.last_tick -= .04
        self.arm.tick()
        self.assertIsNone(self.arm.playback)
        self.assertIn("未对齐起点", self.call("poll")["motion"]["message"])
        self.assertEqual(self.arm.mode, "active")
        self.assertAlmostEqual(self.arm.target[0], self.arm.clip.poses[0][0])
        self.bus.positions[1] = 33584
        self.arm.drive(0)
        self.assertEqual(self.call("poll")["motion"]["route"], "forward")
        self.call("replay", confirmed=True, route="forward")
        self.assertEqual(self.arm.playback.turn, 0)
        self.call("stop", client="other")
        self.assertFalse(self.bus.enabled)
        self.assertIsNone(self.arm.playback)

    def test_record_active_uses_feedback_not_target_and_end_replay_holds(self):
        self.enable()
        self.pad()
        self.call("pad_on", axis=0, value=10)
        self.call("record")
        self.pad(triggers=128)
        self.pad(triggers=128, hat=6)
        self.bus.positions[1] += 15
        self.arm.last_tick -= .04
        self.arm.tick()
        self.pad()
        self.arm.tick()
        self.call("record_end")
        np.testing.assert_allclose(self.arm.clip.poses[-1], self.arm.q)
        self.assertNotAlmostEqual(self.arm.q[0], self.arm.target[0])
        with self.assertRaises(Rejected):
            self.call("replay", confirmed=True, route="rewind")
        self.call("pad_off")
        self.call("replay", confirmed=True, route="rewind")
        self.arm.drive(.02)
        before = self.arm.target.copy()
        self.call("replay_end")
        self.arm.tick()
        np.testing.assert_array_equal(self.arm.target, before)
        self.assertEqual(self.bus.enabled, set(range(1, 6)))

    def test_replay_still_checks_torque_before_sending_any_motor_frame(self):
        self.record_monitor_move()
        self.call("replay", confirmed=True, route="rewind")
        before = len(self.frames())
        with patch.object(self.arm, "gravity", return_value=np.array([0, 0, 0, 2.999, 0, 0])):
            with self.assertRaises(TorqueLimitError) as error:
                self.arm.drive(.04)
            self.assertEqual(len(self.frames()), before)
            self.arm.failure(error.exception)
        self.assertEqual(self.arm.mode, "fault")
        self.assertFalse(self.bus.enabled)
        self.assertIsNone(self.arm.playback)
        self.assertEqual(self.arm.last_tracking_fault["replay"], "rewinding")

    def test_recheck_is_read_only_and_cannot_bypass_enable_or_disabled_feedback(self):
        self.enable()
        old_epoch = self.state["epoch"]
        self.bus.positions[2] += 500
        with self.assertRaises(TrackingError) as trip:
            self.arm.drive(0)
        self.arm.failure(trip.exception)
        fault = self.call("poll")
        self.assertTrue(fault["can_recheck"])
        self.assertFalse(self.bus.enabled)
        before = len(self.frames())
        with self.assertRaises(Rejected):
            self.call("enable", confirmed=True)
        self.bus.enabled.add(3)
        with self.assertRaisesRegex(Rejected, "复查未通过"):
            self.call("recheck")
        self.assertEqual(self.arm.mode, "fault")
        self.assertEqual(self.bus.enabled, {3})
        self.bus.enabled.clear()
        with patch.object(self.arm, "gravity", return_value=np.array([0, 0, 0, 2.999, 0, 0])):
            with self.assertRaisesRegex(Rejected, "估算总力矩"):
                self.call("recheck")
        self.assertEqual(self.arm.mode, "fault")
        state = self.call("recheck")
        self.assertEqual(state["mode"], "monitor")
        self.assertFalse(state["can_recheck"])
        self.assertFalse(self.bus.enabled)
        self.assertEqual({mid for mid, _ in self.frames()[before:]}, {0x7ff})
        self.assertEqual(state["last_tracking_fault"], fault["last_tracking_fault"])
        for args in ({}, dict(confirmed=True, epoch=old_epoch), dict(confirmed=True, epoch=fault["epoch"])):
            with self.assertRaises(Rejected):
                self.call("enable", **args)
        self.call("enable", confirmed=True)
        self.assertEqual(self.arm.mode, "active")
        np.testing.assert_allclose(self.arm.target, self.arm.q)
        self.assertIsNone(self.arm.jog)
        self.assertIsNone(self.arm.playback)

    def test_rewind_trip_recovers_from_last_checked_round_only_on_confirmation(self):
        self.record_monitor_move()
        clip = self.arm.clip
        self.call("replay", confirmed=True, route="rewind")
        self.arm.drive(.04)
        last = self.arm.target.copy()
        with patch.object(self.arm, "gravity", return_value=np.array([0, 0, 0, 2.999, 0, 0])):
            with self.assertRaises(TorqueLimitError) as trip:
                self.arm.drive(.04)
            self.arm.failure(trip.exception)
        motion = self.call("poll")["motion"]
        self.assertEqual(motion["paused"], "replay")
        self.assertAlmostEqual(motion["elapsed"], .04)
        np.testing.assert_allclose(motion["resume_pose"], np.rad2deg(last))
        self.call("recheck")
        with self.assertRaises(Rejected):
            self.call("resume", confirmed=True)
        self.call("enable", confirmed=True)
        self.arm.tick()
        np.testing.assert_allclose(self.arm.target, self.arm.q)
        self.assertIs(self.arm.clip, clip)
        self.assertIsNone(self.arm.playback)
        for args in ({}, dict(client="other", confirmed=True), dict(confirmed=True, at=0)):
            with self.assertRaises(Rejected):
                self.call("resume", **args)
        self.assertEqual(self.call("resume", confirmed=True)["motion"]["phase"], "resuming")
        self.arm.drive(.04)
        np.testing.assert_allclose(self.arm.target, last)
        self.arm.drive(.04)
        self.assertEqual(self.arm.playback.phase, "rewinding")
        self.assertAlmostEqual(self.arm.playback.elapsed, .08)
        self.assertIs(self.arm.clip, clip)
        self.assertNotIn(6, {mid for mid, _ in self.frames()})

    def pause_recording(self):
        self.enable()
        self.call("record")
        self.bus.positions[1] += 18
        self.arm.tick()
        clip = self.arm.recording
        self.bus.positions[2] += 500
        with self.assertRaises(TrackingError) as trip:
            self.arm.tick()
        self.arm.failure(trip.exception)
        self.assertEqual(self.call("poll")["motion"]["paused"], "record")
        self.assertIs(self.arm.paused, clip)
        self.assertIsNone(self.arm.recording)
        return clip

    def test_record_resume_omits_disabled_gap_and_requires_alignment(self):
        clip = self.pause_recording()
        times = list(clip.times)
        self.call("recheck")
        self.call("enable", confirmed=True)
        with self.assertRaisesRegex(Rejected, "续接点"):
            self.call("resume", confirmed=True)
        with self.assertRaises(Rejected):
            self.call("record")
        self.call("stop")
        self.bus.positions[2] -= 500
        self.call("enable", confirmed=True)
        clip.start -= 30  # Simulate time spent disabled and manually realigning.
        self.call("resume", confirmed=True)
        self.assertIs(self.arm.recording, clip)
        self.assertIsNone(self.arm.paused)
        self.bus.positions[1] += 20
        self.arm.tick()
        self.call("record_end")
        self.assertIs(self.arm.clip, clip)
        self.assertEqual(clip.times[:len(times)], times)
        self.assertLess(clip.times[-1] - times[-1], .35)
        self.assertTrue(all(abs(q[1]) < 1e-6 for q in clip.poses))
        self.assertGreater(clip.poses[-1][0], clip.poses[1][0])

    def test_save_partial_recording_without_reenabling(self):
        clip = self.pause_recording()
        before = self.frames()
        motion = self.call("record_end")["motion"]
        self.assertTrue(motion["ready"])
        self.assertNotIn("paused", motion)
        self.assertIs(self.arm.clip, clip)
        self.assertEqual(self.arm.mode, "fault")
        self.assertEqual(before, self.frames())
        self.assertFalse(self.bus.enabled)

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
        self.assertEqual(tuple(self.state["jog_speeds"]), (5, 10, 20))
        self.assertIsNone(self.state["jog"])
        for i in range(5):
            for speed in (-5, 5, -10, 10, -20, 20):
                with self.subTest(axis=i, speed=speed):
                    first = self.call("jog", axis=i, value=speed)["jog"]
                    self.assertEqual((first["axis"], first["source"], first["cycles"]), (i, "web", 0))
                    for _ in range(2):
                        self.arm.drive(.04)
                        live = self.call("jog", axis=i, value=speed)["jog"]
                    self.assertEqual(first["cycles"], 0)
                    self.assertEqual(live["id"], first["id"])
                    self.assertEqual((live["status"], live["cycles"]), ("running", 2))
                    self.assertAlmostEqual(live["speed"], speed)
                    self.assertAlmostEqual(live["target"] - first["start_target"], speed * .08)
                    self.assertEqual(live["angle"], first["start_angle"])  # fixed PTY feedback
                    self.assertAlmostEqual(live["error"], live["target"] - live["angle"])
                    data = [frame for mid, frame in self.frames() if mid == i + 1][-1]
                    change = int.from_bytes(data[:2], "big") - self.bus.positions[i + 1]
                    self.assertAlmostEqual(live["target"], self.arm.direction[i] *
                                           np.rad2deg(change * 25 / 65535), delta=.022)
                    done = self.call("hold")["jog"]
                    self.assertEqual(done, dict(live, status="hold"))
                    self.arm.drive(.04)
                    self.assertAlmostEqual(np.rad2deg(self.arm.target[i]), done["target"])
                    self.assertEqual(self.call("hold")["jog"], done)
        self.assertNotIn(6, {mid for mid, _ in self.frames()})

    def test_fast_jog_still_checks_speed_axis_request_age_and_owner(self):
        self.enable()
        for args in (dict(value=20.01), dict(value=-30), dict(value=15), dict(axis=5),
                     dict(at=time.monotonic() - JOG_TIMEOUT - .01), dict(client="other")):
            with self.subTest(args=args), self.assertRaises(Rejected):
                self.call("jog", **(dict(axis=0, value=20) | args))
        self.assertIsNone(self.arm.jog)
        self.arm.v[0] = np.deg2rad(35.1)
        with self.assertRaisesRegex(RuntimeError, "J1 反馈速度过高"):
            self.arm.check()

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
        self.call("jog", axis=1, value=20)
        before = self.arm.target.copy()
        self.arm.last_input -= JOG_TIMEOUT + .01
        self.arm.tick()
        np.testing.assert_array_equal(self.arm.target, before)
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
        self.call("jog", axis=1, value=20)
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
        self.assertFalse(s["can_recheck"])
        with self.assertRaises(Rejected):
            self.call("recheck")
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
