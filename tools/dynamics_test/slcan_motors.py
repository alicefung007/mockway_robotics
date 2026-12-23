"""Synchronous SLCAN exchanges for the torque controller. No register writes."""

import time


class SlcanMotorGroup:
    # Host-side feedback deadline, independent of the drive's CAN timeout.
    FEEDBACK_TIMEOUT = 0.1
    PREVIEW_RETRY_AFTER = 0.020
    DISABLE_CHECK_AFTER = 0.020
    DISABLE_CHECK_INTERVAL = 0.010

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
        if stopping:
            next_check = time.monotonic() + self.DISABLE_CHECK_AFTER
            queried = set()
        while pending:
            self._check_bus()
            now = time.monotonic()
            if now >= deadline:
                missing = [m.motor_id for m in pending]
                if stopping:
                    enabled = [m.motor_id for m, previous in pending.items()
                               if (s := m.get_state()).timestamp > previous and s.enabled]
                    if enabled:
                        raise TimeoutError(f"未确认失能的电机 {missing}，最新反馈仍为使能 {enabled}")
                raise TimeoutError(f"SLCAN 等待电机 {missing} 反馈超时")
            for motor, previous in list(pending.items()):
                state = motor.get_state()
                if state.timestamp <= previous:
                    continue
                # When rolling back a partial batch the enable or last MIT
                # reply may still be in flight ahead of the disable reply.
                if stopping and state.enabled:
                    continue
                # A monitor reports enabled/fault status without taking ownership.
                if enabled_ids is not None:
                    self._check_state(state, enabled_ids)
                del pending[motor]
            if stopping and now >= next_check:
                # Query only missing acknowledgements. Never replay a control frame.
                for motor in pending:
                    if motor not in queried:
                        queried.add(motor)
                        if not motor.request_status():
                            raise OSError(self.adapter.error or f"电机 {motor.motor_id} 失能状态查询失败")
                        next_check = time.monotonic() + self.DISABLE_CHECK_INTERVAL
                        break
            if pending:
                time.sleep(0.0005)

    @staticmethod
    def _check_state(state, enabled_ids):
        if state.error:
            raise RuntimeError(f"电机 {state.motor_id} 故障: {state.error.name}")
        if state.enabled != (state.motor_id in enabled_ids):
            actual = "使能" if state.enabled else "失能"
            raise RuntimeError(f"电机 {state.motor_id} 使能状态不符，反馈为{actual}")

    def _poll_preview_motor(self, motor, deadline, enabled_ids):
        """Keep only one status request outstanding and share the sweep deadline."""
        pending = {motor: motor.get_state().timestamp}
        retry_at = min(time.monotonic() + self.PREVIEW_RETRY_AFTER, deadline)
        if not motor.request_status():
            raise OSError(self.adapter.error or f"电机 {motor.motor_id} 发送失败")
        try:
            self._wait(pending, enabled_ids, retry_at)
        except TimeoutError:
            if time.monotonic() >= deadline:
                raise
            print(f"\n只读试算：电机 {motor.motor_id} 反馈延迟，补查一次。")
            if not motor.request_status():
                raise OSError(self.adapter.error or f"电机 {motor.motor_id} 补查失败")
            self._wait(pending, enabled_ids, deadline)

    def observe(self):
        """Query all drives without commanding them or suppressing fault feedback."""
        if self.active:
            raise RuntimeError("使能期间不能切换到只读轮询")
        self._exchange(enabled_ids=None)
        return [motor.get_state() for motor in self.motors]

    def _exchange(self, enabled_ids, send=None):
        start = time.monotonic()
        deadline = start + self.FEEDBACK_TIMEOUT
        for motor in self.motors:
            self._check_bus()
            if time.monotonic() >= deadline:
                raise TimeoutError("SLCAN 发送超时")
            if enabled_ids is None or not self.output_ids:
                self._poll_preview_motor(motor, deadline, enabled_ids)
                continue
            # All six drives share one feedback ID. Finish each exchange before
            # sending the next one, keeping a single deadline for the whole sweep.
            previous = motor.get_state().timestamp
            if motor.motor_id in enabled_ids:
                ok = send(motor)
            else:
                ok = motor.request_status()
            if not ok:
                raise OSError(self.adapter.error or f"电机 {motor.motor_id} 发送失败")
            self._wait({motor: previous}, enabled_ids, deadline)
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

    def enable(self, validate_positions):
        if not self.output_ids or self.active:
            raise RuntimeError("SLCAN 未指定出力电机或已请求使能")
        # Validate the same fresh, fault-free, disabled snapshot before any enable.
        validate_positions(self.states())

        def request_enable(motor):
            # A failed write can still have reached the drive.
            self._requested.append(motor)
            return motor.enable()

        try:
            self._exchange(self.output_ids, request_enable)
        except BaseException as cause:
            try:
                self.disable()
            except Exception as stop_error:
                raise RuntimeError(f"使能阶段失败：{str(cause) or type(cause).__name__}；"
                                   f"回退时{stop_error}") from stop_error
            print(f"使能阶段失败：{str(cause) or type(cause).__name__}")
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
        requested_ids = [m.motor_id for m in self._requested]
        self._requested.clear()
        self._last_round = None
        try:
            self._wait(pending, (), time.monotonic() + self.FEEDBACK_TIMEOUT, stopping=True)
        except (OSError, RuntimeError) as exc:
            raise RuntimeError(f"无法确认失能，请检查实机: {exc}") from exc
        print(f"已收到电机 {requested_ids} 的失能反馈。")
