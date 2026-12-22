"""Offline tests. Only the fake CANable's newly allocated PTY is opened."""
import contextlib
import io
import signal
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np
import yaml

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "motor_gui/tests"))
from test_slcan import FakeCanable
import realtime_torque_compensation as rtc
from config_loader import load_config
from dm_motor_driver import WitMotionUSBCAN
from slcan_adapter import SlcanAdapter, decode_frame


def frames(bus):
    return [decode_frame(line) for line in bus.commands if line.startswith(b't')]


class SlcanCompensationTest(unittest.TestCase):
    def setUp(self):
        self.out = io.StringIO()
        self.stack = contextlib.ExitStack()
        self.addCleanup(self.stack.close)
        self.stack.enter_context(contextlib.redirect_stdout(self.out))
        self.stack.enter_context(contextlib.redirect_stderr(self.out))

    def controller(self, *ids):
        bus = self.stack.enter_context(FakeCanable())
        cfg = load_config(can_adapter='slcan', can_port=bus.port)
        ctrl = rtc.RealtimeTorqueController(cfg, slcan_output_ids=ids)
        self.stack.callback(ctrl.shutdown)
        ctrl.setup()
        return bus, ctrl

    def test_adapter_defaults_yaml_and_cli(self):
        data = yaml.safe_load(rtc.DEFAULT_CONFIG_PATH.read_text(encoding='utf-8'))
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'config.yaml'
            data['can'] = {'port': 'original'}
            path.write_text(yaml.safe_dump(data))
            legacy = rtc.RealtimeTorqueController(load_config(path))
            self.assertIsInstance(legacy.can_adapter, WitMotionUSBCAN)
            self.assertEqual(legacy.can_adapter.baudrate, 921600)
            data['can'].update(adapter='slcan', can_baudrate=500000)
            path.write_text(yaml.safe_dump(data))
            slcan = rtc.RealtimeTorqueController(load_config(path))
            self.assertIsInstance(slcan.can_adapter, SlcanAdapter)
            self.assertEqual(slcan.can_adapter.baudrate, 115200)
            self.assertEqual(slcan.can_adapter.can_baudrate, 500000)
            cfg = load_config(path, serial_baudrate=230400, can_port='override', can_bitrate=125000)
            self.assertEqual((cfg.can_port, cfg.can_serial_baudrate, cfg.can_baudrate),
                             ('override', 230400, 125000))
            data['can']['adapter'] = 'typo'
            path.write_text(yaml.safe_dump(data))
            with self.assertRaises(ValueError):
                load_config(path)

    def test_bad_configuration_never_opens_port(self):
        with patch.object(SlcanAdapter, 'open') as slcan, patch.object(WitMotionUSBCAN, 'open') as wit:
            for args in (['--can-bitrate', '123'], ['--slcan-output-ids', '6'],
                         ['--slcan-output-ids', '9'], ['--demo', 'preview', '--slcan-output-ids', '2'],
                         ['--config', 'missing-config.yaml']):
                self.assertEqual(rtc.main(['--can-adapter', 'slcan', '--can-port', 'unused',
                                           '--demo', 'gravity', *args]), 1, args)
            for field, value in [('motor_id', 16), ('master_id', 3), ('direction', 0)]:
                cfg = load_config(can_adapter='slcan', can_port='unused')
                setattr(cfg.motors[0], field, value)
                with self.assertRaises(ValueError):
                    rtc.RealtimeTorqueController(cfg)
            slcan.assert_not_called()
            wit.assert_not_called()

    def test_cli_preview_only_sends_six_status_requests(self):
        with FakeCanable() as bus:
            result = rtc.main(['--can-adapter', 'slcan', '--can-port', bus.port,
                               '--can-bitrate', '500000', '--demo', 'preview'])
            self.assertEqual(result, 0, self.out.getvalue())
            self.assertIn('关节重力矩试算', self.out.getvalue())
            self.assertTrue(bus.wait_for(lambda: len(bus.commands) >= 10))
            self.assertEqual(bus.commands[:3], [b'C', b'S6', b'O'])
            self.assertEqual(frames(bus), [(0x7ff, bytes([i, 0, 0xcc, 0, 0, 0, 0, 0]))
                                            for i in range(1, 7)])
            self.assertEqual(bus.commands[-1], b'C')

    def test_cli_interrupt_closes_port_without_control_frames(self):
        with FakeCanable() as bus:
            args = [sys.executable, '-B', str(HERE / 'realtime_torque_compensation.py'),
                    '--can-adapter', 'slcan', '--can-port', bus.port, '--demo', 'gravity']
            with subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT) as proc:
                try:
                    self.assertTrue(bus.wait_for(lambda: len(frames(bus)) >= 12, timeout=5))
                    proc.send_signal(signal.SIGINT)
                    output, _ = proc.communicate(timeout=3)
                    self.assertEqual(proc.returncode, 0, output.decode())
                finally:
                    if proc.poll() is None:
                        proc.kill()
            self.assertTrue(bus.wait_for(lambda: bus.commands[-1] == b'C'))
            self.assertEqual({mid for mid, _ in frames(bus)}, {0x7ff})

    def test_gravity_loop_read_only_by_default(self):
        bus, ctrl = self.controller()
        ctrl.start_control()
        self.assertTrue(bus.wait_for(lambda: len(frames(bus)) >= 13))
        ctrl.stop_control()
        ctrl.wait_control()
        snap = ctrl.get_state_snapshot()
        q = ((32768 + np.arange(1, 7) * 100) * 25 / 65535 - 12.5) * [1, 1, -1, 1, 1, 1]
        np.testing.assert_allclose(snap['q'], q)
        np.testing.assert_allclose(snap['tau'], ctrl.dynamics.compute_gravity(q), atol=1e-12)
        with self.assertRaises(RuntimeError):
            ctrl.send_torque_command(snap['tau'])
        with self.assertRaises(RuntimeError):
            ctrl.enable_motors()
        self.assertEqual({i for i, data in frames(bus)}, {0x7ff})

    def test_interactive_menu_never_enables_before_start(self):
        with FakeCanable() as bus, patch('builtins.input', return_value='0'):
            result = rtc.main(['--can-adapter', 'slcan', '--can-port', bus.port,
                               '--demo', 'interactive', '--slcan-output-ids', '2'])
            self.assertEqual(result, 0, self.out.getvalue())
            self.assertTrue(bus.wait_for(lambda: len(bus.commands) == 4))
            self.assertEqual(bus.commands, [b'C', b'S8', b'O', b'C'])

    def test_cli_interrupt_reports_unconfirmed_disable(self):
        with FakeCanable() as bus:
            # Simulate the loss of feedback while stopping the virtual motor.
            def choice(prompt=''):
                if prompt:
                    return '1'
                self.assertTrue(bus.wait_for(lambda: len(frames(bus)) >= 18))
                bus.respond = False
                raise KeyboardInterrupt

            with patch('builtins.input', side_effect=choice):
                result = rtc.main(['--can-adapter', 'slcan', '--can-port', bus.port,
                                   '--demo', 'interactive', '--slcan-output-ids', '2'])
            self.assertEqual(result, 1, self.out.getvalue())
            self.assertIn('无法确认失能', self.out.getvalue())
            self.assertTrue(bus.wait_for(lambda: bus.commands[-1] == b'C'))
            self.assertEqual(frames(bus)[-1], (2, bytes.fromhex('FFFFFFFFFFFFFFFD')))

    def test_selected_outputs_and_direction_on_the_wire(self):
        bus, ctrl = self.controller(2, 3)
        ctrl.start_control()
        self.assertTrue(bus.wait_for(lambda: len(frames(bus)) >= 24))
        ctrl.stop_control()
        ctrl.wait_control()
        self.assertFalse(bus.enabled)
        tau = ctrl.get_state_snapshot()['tau']
        commands = [(i, data) for i, data in frames(bus) if i != 0x7ff]
        self.assertEqual({i for i, data in commands}, {2, 3})
        for i, sign in [(2, 1), (3, -1)]:
            sent = [data for mid, data in commands if i == mid]
            self.assertEqual(sent[0], bytes.fromhex('FFFFFFFFFFFFFFFC'))
            self.assertEqual(sent[-1], bytes.fromhex('FFFFFFFFFFFFFFFD'))
            self.assertGreater(len(sent), 2)
            for data in sent[1:-1]:
                value = (int.from_bytes(data[6:], 'big') & 4095) * 56 / 4095 - 28
                self.assertAlmostEqual(value, sign * tau[i - 1], delta=56 / 4095)

    def test_no_takeover_or_disable_if_other_axis_already_enabled(self):
        bus, ctrl = self.controller(2)
        bus.enabled.add(4)
        with self.assertRaisesRegex(RuntimeError, '使能状态'):
            ctrl.start_control()
        ctrl.shutdown()
        self.assertEqual(bus.enabled, {4})
        self.assertEqual({i for i, data in frames(bus)}, {0x7ff})

    def test_partial_enable_failure_cleans_up_only_requested_axes(self):
        bus, ctrl = self.controller(2, 3, 4)
        with patch.object(ctrl.motors[2], 'enable', return_value=False):
            with self.assertRaisesRegex(OSError, '发送失败'):
                ctrl.start_control()
        self.assertFalse(bus.enabled)
        self.assertEqual([i for i, data in frames(bus) if i != 0x7ff], [2, 2, 3])

    def test_missing_feedback_stops_loop_and_disables(self):
        bus, ctrl = self.controller(2)
        motor = ctrl.motors[5]
        original = motor.request_status
        # Drop the response of a feedback-only joint on the first control tick.
        with patch.object(motor, 'request_status') as req:
            req.side_effect = lambda: original() if req.call_count <= 2 else True
            ctrl.start_control()
            with self.assertRaisesRegex(TimeoutError, '反馈超时'):
                ctrl.wait_control(1.0)
        self.assertFalse(bus.enabled)
        self.assertEqual(len([i for i, data in frames(bus) if i == 2]), 3)

    def test_unconfirmed_disable_reports_error(self):
        bus, ctrl = self.controller(2)
        ctrl.start_control()
        self.assertTrue(bus.wait_for(lambda: len(frames(bus)) >= 18))
        with patch.object(ctrl.motors[1], 'disable', return_value=False):
            ctrl.stop_control()
        with self.assertRaisesRegex(RuntimeError, '无法确认失能'):
            ctrl.wait_control()
        self.assertEqual(bus.enabled, {2})

    def test_missing_preflight_feedback_never_enables(self):
        bus, ctrl = self.controller(2)
        bus.respond = False
        with self.assertRaises(TimeoutError):
            ctrl.start_control()
        self.assertEqual({mid for mid, _ in frames(bus)}, {0x7ff})

    def test_failing_send_stops_loop_and_disables(self):
        bus, ctrl = self.controller(2, 3)
        with patch.object(ctrl.motors[1], 'control_mit', return_value=False):
            ctrl.start_control()
            with self.assertRaisesRegex(OSError, '发送失败'):
                ctrl.wait_control(1.0)
        self.assertFalse(bus.enabled)


if __name__ == "__main__":
    unittest.main()
