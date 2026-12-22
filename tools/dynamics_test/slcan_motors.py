"""Synchronous SLCAN exchanges for the torque controller. No register writes."""

import time


class SlcanMotorGroup:
    # Host-side feedback deadline, independent of the drive's CAN timeout.
    FEEDBACK_TIMEOUT = 0.1

    def __init__(self, adapter, motors, output_ids):
        self.adapter = adapter
        self.motors = motors
        self.output_ids = frozenset(output_ids)
        self._requested = []
        self._last_round = None

    @property
    def active(self):
        return bool(self._requested)

    def _check_bus(self):
        if self.adapter.error:
            raise OSError(self.adapter.error)

    def _wait(self, pending, enabled_ids, deadline, *, stopping=False):
        # DMMotor has already filtered by master ID, payload ID and length.
        # One fresh response per request, including the feedback-only axes.
        while pending:
            self._check_bus()
            if time.monotonic() >= deadline:
                missing = [m.motor_id for m in pending]
                raise TimeoutError(f"SLCAN 等待电机 {missing} 反馈超时")
            for motor, previous in list(pending.items()):
                state = motor.get_state()
                if state.timestamp <= previous:
                    continue
                # When rolling back a partial batch the enable or last MIT
                # reply may still be in flight ahead of the disable reply.
                if stopping and state.enabled:
                    continue
                self._check_state(state, enabled_ids)
                del pending[motor]
            if pending:
                time.sleep(0.0005)

    @staticmethod
    def _check_state(state, enabled_ids):
        if state.error:
            raise RuntimeError(f"电机 {state.motor_id} 故障: {state.error.name}")
        if state.enabled != (state.motor_id in enabled_ids):
            raise RuntimeError(f"电机 {state.motor_id} 使能状态不符")

    def _exchange(self, enabled_ids, send=None):
        start = time.monotonic()
        deadline = start + self.FEEDBACK_TIMEOUT
        pending = {}
        for motor in self.motors:
            self._check_bus()
            if time.monotonic() >= deadline:
                raise TimeoutError("SLCAN 发送超时")
            pending[motor] = motor.get_state().timestamp
            if motor.motor_id in enabled_ids:
                ok = send(motor)
            else:
                ok = motor.request_status()
            if not ok:
                raise OSError(self.adapter.error or f"电机 {motor.motor_id} 发送失败")
        self._wait(pending, enabled_ids, deadline)
        self._last_round = start

    def states(self):
        if not self.active:
            self._exchange(())
        return self._checked_states()

    def _checked_states(self):
        self._check_bus()
        if self._last_round is None or time.monotonic() - self._last_round > self.FEEDBACK_TIMEOUT:
            raise TimeoutError("SLCAN 六轴反馈已过期")
        expected = self.output_ids if self.active else ()
        states = [motor.get_state() for motor in self.motors]
        for state in states:
            self._check_state(state, expected)
        return states

    def enable(self):
        if not self.output_ids or self.active:
            raise RuntimeError("SLCAN 未指定出力电机或已请求使能")
        self.states()  # Refuse to take over a running or faulted motor.

        def request_enable(motor):
            # A failed write can still have reached the drive.
            self._requested.append(motor)
            return motor.enable()

        try:
            self._exchange(self.output_ids, request_enable)
        except BaseException:
            self.disable()
            raise

    def command(self, send):
        if not self.active:
            raise RuntimeError("SLCAN 未使能，禁止发送力矩")
        self._checked_states()
        self._exchange(self.output_ids, send)

    def disable(self):
        # Never disable a motor we only observed. Try every requested drive
        # even if another one no longer responds.
        if not self._requested:
            return
        pending = {}
        for motor in self._requested:
            pending[motor] = motor.get_state().timestamp
            try:
                if not motor.disable():
                    print(f"警告: 电机 {motor.motor_id} 失能发送失败")
            except Exception as exc:
                print(f"警告: 电机 {motor.motor_id} 失能发送失败: {exc}")
        self._requested.clear()
        self._last_round = None
        try:
            self._wait(pending, (), time.monotonic() + self.FEEDBACK_TIMEOUT, stopping=True)
        except (OSError, RuntimeError) as exc:
            raise RuntimeError(f"无法确认失能，请检查实机: {exc}") from exc
