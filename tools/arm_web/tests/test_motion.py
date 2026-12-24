"""Deterministic motion timing tests. Angles in the controller are radians."""
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from motion import MAX_SECONDS, Playback, Recording


class MotionTests(unittest.TestCase):
    def setUp(self):
        self.axes = np.array([True] * 5 + [False])
        self.zero = np.zeros(6)
        self.bend = np.deg2rad([4., 0, 0, 0, 0, 90])
        self.end = np.deg2rad([4., -2, 0, 0, 0, 150])
        self.clip = Recording(100, self.zero)
        self.clip.sample(100.5, self.bend)
        self.clip.sample(101, self.bend)
        self.clip.sample(101.0625, self.end)

    def test_simulator_interpolates_and_preserves_pause_and_j6(self):
        player = Playback(self.clip)
        np.testing.assert_allclose(player.at(.25), self.bend / 2)
        np.testing.assert_allclose(player.at(.75), self.bend)
        np.testing.assert_allclose(player.at(1.03125), (self.bend + self.end) / 2)
        np.testing.assert_allclose(player.step(2, self.zero, self.zero), self.end)
        self.assertTrue(player.finished)

    def test_reverse_follows_corner_then_replays_with_speed_cap(self):
        target = self.end.copy()
        target[5] = .9
        player = Playback(self.clip, target=target, axes=self.axes, rewind=True, speeds=(5, 10, 20))
        # Return via the elbow, never diagonally across the corner.
        self.assertAlmostEqual(player.turn, .6)
        self.assertAlmostEqual(player.times[-1], .6 + .5 + .5 + .1)
        np.testing.assert_allclose(player.at(.1)[:2], np.deg2rad([4, -1]))
        np.testing.assert_allclose(player.at(.2)[:2], self.bend[:2], atol=1e-12)
        np.testing.assert_allclose(player.at(.4)[:2], np.deg2rad([2, 0]), atol=1e-12)
        np.testing.assert_allclose(player.at(1.35)[:2], self.bend[:2])
        np.testing.assert_allclose(player.at(1.65)[:2], np.deg2rad([4, -1]))
        np.testing.assert_allclose(player.poses[:, 5], .9)
        # No automatic forward motion when the measured arm has not returned.
        player.step(2, self.end, self.zero)
        for q, v in [(self.end, self.zero), (self.zero, np.ones(6))]:
            np.testing.assert_allclose(player.step(.04, q, v)[:5], 0, atol=1e-12)
            self.assertEqual(player.phase, "settling")
        self.assertGreater(player.step(.04, self.zero, self.zero)[0], 0)
        self.assertEqual(player.phase, "playing")

    def test_align_slews_from_held_target_and_rate_limits_multi_axis_move(self):
        clip = Recording(0, self.zero)
        clip.sample(.01, np.deg2rad([6, -3, 1, 0, 0, 90]))
        target = np.deg2rad([-.5, 0, 0, 0, 0, 45])
        player = Playback(clip, target=target, axes=self.axes, speeds=(5, 10, 20))
        self.assertAlmostEqual(np.rad2deg(player.step(.04, self.zero, self.zero)[0]), -.1)
        self.assertAlmostEqual(player.times[-1], .35)
        np.testing.assert_allclose(np.rad2deg(player.at(.2)), [3, -1.5, .5, 0, 0, 45])

    def test_resume_keeps_last_checked_frame_even_if_next_target_was_rejected(self):
        p = Playback(self.clip, target=self.zero, axes=self.axes, speeds=(5, 10, 20))
        p.step(.04, self.zero, self.zero)
        last = p.step(.25, self.zero, self.zero)
        p.commit()
        p.step(.1, last, self.zero)
        p.pause()
        self.assertAlmostEqual(p.elapsed, .25)
        self.assertEqual(p.phase, "playing")
        held = last.copy()
        held[0] -= np.deg2rad(.8)
        p.resume(held)
        self.assertAlmostEqual(np.rad2deg(p.step(.04, held, self.zero)[0] - held[0]), .4)
        p.commit()
        p.pause()
        self.assertEqual(p.phase, "playing")
        p.resume(last)
        np.testing.assert_allclose(p.step(.04, last, self.zero), p.at(.29))
        self.assertAlmostEqual(p.elapsed, .29)

    def test_select_endpoint_and_ignore_read_only_motion(self):
        self.assertEqual(self.clip.route(self.zero, self.axes), "forward")
        self.assertEqual(self.clip.route(self.end, self.axes), "rewind")
        self.assertIsNone(self.clip.route(self.end / 2, self.axes))
        q = self.zero.copy()
        clip = Recording(0, q)
        q[5] = 1
        clip.sample(.1, q)
        self.assertFalse(clip.moved(self.axes))
        self.assertTrue(clip.moved(slice(None)))
        self.assertEqual(clip.route(q, self.axes), "forward")
        clip.sample(MAX_SECONDS + .01, q)
        self.assertEqual(clip.times[-1], MAX_SECONDS)
