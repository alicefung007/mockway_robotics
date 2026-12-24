"""Timestamped joint feedback and a single, rate-limited pass through a recording."""
import math

import numpy as np


MAX_SECONDS = 300
ALIGN_DEG = 1
RETURN_SPEED_DEG = 10
SETTLE_SECONDS = 2


class Recording:
    def __init__(self, now, q):
        self.start = now
        self.times = [0.]
        self.poses = [q.copy()]

    def sample(self, now, q):
        t = min(now - self.start, MAX_SECONDS)
        if t > self.times[-1]:
            self.times.append(t)
            self.poses.append(q.copy())

    def moved(self, axes):
        return bool(np.any(np.ptp(self.poses, axis=0)[axes] > math.radians(.05)))

    def resume(self, now):
        # Omit the disabled interval and any manual repositioning.
        self.start = now - self.times[-1]

    def route(self, q, axes):
        """Choose the closer endpoint, preferring the start for a closed path."""
        distances = [np.max(np.abs((q - self.poses[i])[axes])) for i in (0, -1)]
        if min(distances) > math.radians(ALIGN_DEG):
            return None
        return "forward" if distances[0] <= distances[1] else "rewind"


class Playback:
    def __init__(self, clip, *, target=None, axes=None, rewind=False, speeds=None):
        self.elapsed = self.turn = self.wait = 0.
        self.phase = "playing"
        self.poses = np.array(clip.poses)
        self.times = np.array(clip.times)
        if target is None:  # Simulation starts directly at the recorded first frame.
            return

        self.axes = axes
        self.poses[:, ~axes] = target[~axes]  # Feedback-only joints never get targets.
        # Stretch each interval equally for all axes, preserving the joint path
        # and any pauses. Never compress the original forward timing.
        steps = np.max(np.abs(np.diff(self.poses, axis=0)), axis=1)
        forward = np.maximum(np.diff(self.times), steps / math.radians(speeds[-1]))
        # Start at the last *commanded* target, even when feedback lags it.
        # Retrace the samples in reverse at low speed, skipping stationary waits.
        back = self.poses[:0:-1] if rewind else self.poses[:0]
        self.poses = np.vstack((target, back, self.poses))
        approach = np.max(np.abs(np.diff(self.poses[:len(back)+2], axis=0)), axis=1)
        self.times = np.cumsum(np.r_[0., approach / math.radians(RETURN_SPEED_DEG), forward])
        self.turn = self.times[len(back)+1]
        self.phase = "rewinding" if rewind else "aligning"
        self.commit()

    def commit(self):
        # step() runs before the MIT preflight. Only checkpoint a round after
        # every output was sent and the complete feedback round passed checks.
        if self.phase != "resuming":
            self.checkpoint = (self.elapsed, self.phase)

    def pause(self):
        self.elapsed, self.phase = self.checkpoint
        self.wait = 0.

    def resume(self, target):
        self.poses[:, ~self.axes] = target[~self.axes]
        self.join_target = target.copy()
        self.phase = "resuming"

    @property
    def finished(self):
        return self.elapsed >= self.times[-1]

    def step(self, dt, q, v):
        if self.phase == "resuming":
            delta = self.at(self.elapsed) - self.join_target
            distance = np.max(np.abs(delta))
            if distance > 0:
                step = math.radians(RETURN_SPEED_DEG) * dt
                self.join_target = (self.join_target + delta * (step / distance)
                                    if step < distance else self.at(self.elapsed))
                return self.join_target.copy()
        if self.phase in ("settling", "resuming"):
            first = self.at(self.elapsed)
            if (np.max(np.abs((q - first)[self.axes])) > math.radians(ALIGN_DEG)
                    or np.max(np.abs(v[self.axes])) > math.radians(5)):
                self.wait += dt
                return first
            self.phase = "playing" if self.phase == "settling" else self.checkpoint[1]
            self.wait = 0.
        if self.phase == "playing":
            self.elapsed = min(self.elapsed + dt, self.times[-1])
        else:
            # Reach the first frame and check actual alignment before going forward.
            self.elapsed = min(self.elapsed + dt, self.turn)
            if self.elapsed >= self.turn:
                self.phase = "settling"
        return self.at(self.elapsed)

    def at(self, t):
        i = self.times.searchsorted(t, side="right")
        if i == len(self.times):
            return self.poses[-1].copy()
        a = (t - self.times[i-1]) / (self.times[i] - self.times[i-1])
        return self.poses[i-1] + a * (self.poses[i] - self.poses[i-1])
