"""Offline tests. Only the fake CANable's newly allocated PTY is opened."""
import contextlib
import csv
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
from config_loader import load_config, load_slcan_zero, validate_config
from dm_motor_driver import WitMotionUSBCAN
from slcan_adapter import SlcanAdapter, decode_frame


ZERO_FILE = HERE.parents[1] / 'doc' / '竖直卡位读数-20261222-211027.csv'
J2_GRAVITY_SCALE = 1.08
J3_ALIGNED = 38013  # Inferred from the aligned console reading on 2026-12-24.
J3_PREVIOUS_ZERO = 21547  # 2026-12-22, one turn away from the current alignment.
J5_ALIGNED = 33049  # +359.569 degrees measured against the original 16598 reference
J5_NEGATIVE_STOP = 25296  # Cable or housing restriction, 2026-12-22 22:34:42.


def reference_rows():
    with ZERO_FILE.open(encoding='utf-8') as f:
        return list(csv.DictReader(f))


def frames(bus):
    return [decode_frame(line) for line in bus.commands if line.startswith(b't')]


def set_aligned_positions(bus):
    bus.positions[3] = J3_ALIGNED
    bus.positions[5] = J5_ALIGNED
    bus.positions[6] = int(reference_rows()[5]['position_u16'])


class SlcanCompensationTest(unittest.TestCase):
    def setUp(self):
        self.out = io.StringIO()
        self.stack = contextlib.ExitStack()
        self.addCleanup(self.stack.close)
        self.stack.enter_context(contextlib.redirect_stdout(self.out))
        self.stack.enter_context(contextlib.redirect_stderr(self.out))

    def controller(self, *ids):
        bus = self.stack.enter_context(FakeCanable())
        if ids:
            set_aligned_positions(bus)
        cfg = load_config(can_adapter='slcan', can_port=bus.port)
        ctrl = rtc.RealtimeTorqueController(cfg, slcan_output_ids=ids)
        self.stack.callback(ctrl.shutdown)
        ctrl.setup()
        return bus, ctrl

    def test_adapter_defaults_yaml_and_cli(self):
        self.assertIsNone(load_config().slcan_zero_file)
        self.assertTrue(all(m.slcan_zero_correction is None for m in load_config().motors))
        data = yaml.safe_load(rtc.DEFAULT_CONFIG_PATH.read_text(encoding='utf-8'))
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'config.yaml'
            data['can'] = {'port': 'original'}
            path.write_text(yaml.safe_dump(data))
            legacy = rtc.RealtimeTorqueController(load_config(path))
            self.assertIsInstance(legacy.can_adapter, WitMotionUSBCAN)
            self.assertEqual(legacy.can_adapter.baudrate, 921600)
            self.assertEqual(legacy.config.motors[1].slcan_gravity_scale, 1.0)
            data['can'].update(adapter='slcan', can_baudrate=500000)
            path.write_text(yaml.safe_dump(data))
            with self.assertRaisesRegex(ValueError, 'slcan_zero_file'):
                load_config(path)
            for motor in data['motors']:
                motor.pop('slcan_zero_correction', None)
                motor.pop('slcan_gravity_scale', None)
            path.write_text(yaml.safe_dump(data))
            slcan = rtc.RealtimeTorqueController(load_config(path))
            self.assertIsNone(slcan.config.slcan_zero_file)
            self.assertEqual(slcan.config.motors[1].slcan_gravity_scale, 1.0)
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

    def test_corrected_vertical_zero_and_multiturn_offsets(self):
        bus, ctrl = self.controller()
        self.assertEqual(ctrl.config.slcan_zero_file, ZERO_FILE)
        for row in reference_rows():
            ctrl._unified_can_callback(0, bytes.fromhex(row['feedback_hex']), 0)
        states = [m.get_state() for m in ctrl.motors]
        with patch.object(ctrl._slcan, 'states', return_value=states):
            original_q, _ = ctrl.get_current_state()
            self.assertAlmostEqual(np.rad2deg(original_q[2]), 0.262, places=3)
            self.assertAlmostEqual(np.rad2deg(original_q[4]), -359.569, places=3)
            states[2].position = J3_ALIGNED / 65535 * 25 - 12.5
            states[4].position = J5_ALIGNED / 65535 * 25 - 12.5
            q, v = ctrl.get_current_state()
            np.testing.assert_allclose(q, 0, atol=1e-12)
            np.testing.assert_allclose(ctrl.compute_compensation_torque(q, v), 0, atol=1e-12)
            np.testing.assert_allclose(v, np.array([s.velocity for s in states]) * [1, 1, -1, 1, 1, 1])

            states[2].position += 25 / 65535
            states[4].position += 2 * np.pi
            states[5].position -= 2 * np.pi
            q, _ = ctrl.get_current_state()
            np.testing.assert_allclose(q, [0, 0, -25 / 65535, 0, 2 * np.pi, -2 * np.pi], atol=1e-12)
        self.assertEqual(frames(bus), [])

    def test_j3_alignment_and_turn_mismatch_before_enable(self):
        bus, ctrl = self.controller(1, 2, 3, 4, 5)
        # Replay the six positions inferred from the 2026-12-24 monitor snapshot.
        bus.positions.update(enumerate([33613, 34369, J3_ALIGNED, 31100, 33030, 59494], 1))
        q, _ = ctrl.get_current_state()
        np.testing.assert_allclose(np.rad2deg(q), [0.634, 0.568, 0, 0.940, -0.415, 6.098],
                                   atol=0.0005)
        self.assertAlmostEqual(q[2], 0)
        bus.positions[3] = J3_PREVIOUS_ZERO
        with self.assertRaisesRegex(RuntimeError, r'URDF 限位.*J3 359\.90'):
            ctrl.start_control('gravity')
        self.assertFalse(bus.enabled)
        self.assertEqual({mid for mid, _ in frames(bus)}, {0x7ff})

    def test_j5_correction_is_bound_to_the_original_record(self):
        config = load_config(can_adapter='slcan', can_port='offline')
        for change in ({'reference_u16': 16599}, {'aligned_u16': -1}, {'aligned_u16': 65536},
                       {'aligned_u16': True}, {'aligned_u16': 33049.0}, {'extra': 0}):
            with self.subTest(change=change):
                config.motors[4].slcan_zero_correction = dict(reference_u16=16598, aligned_u16=J5_ALIGNED) | change
                with self.assertRaisesRegex(ValueError, 'J5 零点校正'):
                    load_slcan_zero(ZERO_FILE, config.motors)
        config.motors[4].slcan_zero_correction = None
        self.assertAlmostEqual(load_slcan_zero(ZERO_FILE, config.motors)[4], -6.168268864)

    def test_j5_measured_positions_and_margin(self):
        bus, ctrl = self.controller()
        for code, expected_deg in [(J5_NEGATIVE_STOP, -169.457), (31749, -28.414),
                                   (33049, 0), (33677, 13.726), (41294, 180.210), (46155, 286.457)]:
            bus.positions[5] = code
            q, _ = ctrl.get_current_state()
            self.assertAlmostEqual(np.rad2deg(q[4]), expected_deg, places=3)
        model = ctrl.dynamics.model
        stop = (J5_NEGATIVE_STOP - J5_ALIGNED) * 25 / 65535
        self.assertAlmostEqual(model.lowerPositionLimit[4], np.ceil((stop + np.deg2rad(20)) * 1000) / 1000)
        self.assertAlmostEqual(model.upperPositionLimit[4], 4.650)
        self.assertGreaterEqual(286.457 - np.rad2deg(model.upperPositionLimit[4]), 20)
        self.assertEqual({i for i, _ in frames(bus)}, {0x7ff})

    def test_j5_endpoint_and_margin_refuse_enable_without_sending_control(self):
        bus, ctrl = self.controller(1, 2, 3, 4, 5)
        for code in (J5_NEGATIVE_STOP, 26212, 45239, 45500, 46155):
            bus.positions[5] = code
            with self.subTest(code=code), self.assertRaisesRegex(RuntimeError, 'URDF 限位.*J5'):
                ctrl.start_control('gravity')
        self.assertFalse(bus.enabled)
        self.assertEqual({i for i, _ in frames(bus)}, {0x7ff})

    def test_j5_working_range_and_negative_limit_crossing(self):
        bus, ctrl = self.controller(1, 2, 3, 4, 5)
        for code in (45238, 31749, 26213):
            bus.positions[5] = code
            q, _ = ctrl.get_current_state()
            self.assertAlmostEqual(q[4], (code - J5_ALIGNED) * 25 / 65535)
        # First in-range code at startup, then one count past the lower bound.
        ctrl.enable_motors()
        bus.positions[5] = 26212
        ctrl.start_control('gravity')
        with self.assertRaisesRegex(RuntimeError, 'URDF 限位.*J5'):
            ctrl.wait_control(1)
        self.assertFalse(bus.enabled)
        commands = [data for mid, data in frames(bus) if mid == 5]
        self.assertEqual(len(commands), 3)  # Enable, one MIT command, disable.
        self.assertAlmostEqual(int.from_bytes(commands[1][:2], 'big'), 26213, delta=1)
        self.assertEqual(commands[-1], bytes.fromhex('FFFFFFFFFFFFFFFD'))

    def test_j5_correction_preserves_motor_position_in_mit_commands(self):
        bus, ctrl = self.controller(1, 2, 3, 4, 5)
        bus.positions[5] = 41294
        ctrl.start_control('gravity')
        self.assertTrue(bus.wait_for(lambda: len(frames(bus)) >= 18))
        ctrl.stop_control()
        ctrl.wait_control()
        sent = [data for mid, data in frames(bus) if mid == 5]
        self.assertGreater(len(sent), 2)
        for data in sent[1:-1]:
            self.assertAlmostEqual(int.from_bytes(data[:2], 'big'), 41294, delta=1)
        self.assertFalse(bus.enabled)

    def test_zero_file_relative_to_yaml_and_invalid_records_rejected(self):
        data = yaml.safe_load(rtc.DEFAULT_CONFIG_PATH.read_text(encoding='utf-8'))
        data['can']['slcan_zero_file'] = 'zero.csv'
        rows = reference_rows()
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'config.yaml'
            path.write_text(yaml.safe_dump(data), encoding='utf-8')
            cfg = load_config(path, can_adapter='slcan', can_port='unused')
            zero = path.with_name('zero.csv')
            self.assertEqual(cfg.slcan_zero_file, zero.resolve())
            with self.assertRaises(FileNotFoundError):
                rtc.RealtimeTorqueController(cfg)
            for changes in ({'joint': 'J4'}, {'direction': '1'}, {'joint_rad': 'nan'},
                            {'joint_rad': '1.996452277'}, {'position_u16': '38002'},
                            {'feedback_hex': '0494717ff7fb1b19'}):
                with self.subTest(changes=changes):
                    with zero.open('w', encoding='utf-8', newline='') as f:
                        writer = csv.DictWriter(f, fieldnames=rows[0].keys())
                        writer.writeheader()
                        writer.writerows([*rows[:2], dict(rows[2], **changes), *rows[3:]])
                    with self.assertRaises(ValueError):
                        rtc.RealtimeTorqueController(cfg)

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
            for scale in (True, '1.08', None, 0.94, 1.081, float('nan'), float('inf')):
                cfg = load_config(can_adapter='slcan', can_port='unused')
                cfg.motors[1].slcan_gravity_scale = scale
                with self.subTest(scale=scale), self.assertRaisesRegex(ValueError, 'slcan_gravity_scale'):
                    rtc.RealtimeTorqueController(cfg)
            slcan.assert_not_called()
            wit.assert_not_called()

    def test_higher_gravity_scale_only_for_configured_j2(self):
        cfg = load_config(can_adapter='slcan', can_port='unused')
        self.assertEqual([m.slcan_gravity_scale for m in cfg.motors],
                         [1.0, J2_GRAVITY_SCALE, 1.0, 1.0, 1.0, 1.0])
        for motor in cfg.motors:
            if motor.motor_id == 2:
                continue
            with self.subTest(motor=motor.motor_id):
                motor.slcan_gravity_scale = 1.05
                self.assertEqual(validate_config(cfg), [])
                motor.slcan_gravity_scale = 1.06
                self.assertIn('slcan_gravity_scale', ' '.join(validate_config(cfg)))
                motor.slcan_gravity_scale = 1.0

        j2 = cfg.motors[1]
        for field, value in [('motor_id', 7), ('motor_type', cfg.motors[0].motor_type)]:
            with self.subTest(field=field), patch.object(j2, field, value):
                self.assertIn('slcan_gravity_scale', ' '.join(validate_config(cfg)))
        cfg.motors[1], cfg.motors[2] = cfg.motors[2], cfg.motors[1]
        self.assertIn('slcan_gravity_scale', ' '.join(validate_config(cfg)))

    def test_j2_gravity_scale_preserves_sign_other_joints_and_modes(self):
        _, ctrl = self.controller()
        v = np.zeros(6)
        for angle in (-90, 0, 90):
            with self.subTest(angle=angle):
                q = np.deg2rad([0, angle, 0, 0, 0, 0])
                g = ctrl.dynamics.compute_gravity(q).copy()
                expected = g.copy()
                expected[1] *= J2_GRAVITY_SCALE
                np.testing.assert_allclose(ctrl.compute_compensation_torque(q, v, 'gravity'), expected)
                np.testing.assert_allclose(ctrl.compute_compensation_torque(q, v, 'full_dynamics'), g, atol=1e-12)
                np.testing.assert_array_equal(ctrl.compute_compensation_torque(q, v, 'none'), v)

    def test_j2_gravity_scale_limits_adjusted_torque_and_rejects_nonfinite(self):
        _, ctrl = self.controller()
        q = np.zeros(6)
        g = np.zeros(6)
        with patch.object(ctrl.dynamics, 'compute_gravity', return_value=g):
            for sign in (-1, 1):
                g[1] = sign * 8.95
                self.assertEqual(ctrl.compute_compensation_torque(q, q)[1], sign * 9.0)
                self.assertEqual(g[1], sign * 8.95)
            g[1] = np.inf
            with self.assertRaisesRegex(RuntimeError, 'J2.*非有限'):
                ctrl.compute_compensation_torque(q, q)

    def test_cli_preview_only_sends_six_status_requests(self):
        with FakeCanable() as bus:
            result = rtc.main(['--can-adapter', 'slcan', '--can-port', bus.port,
                               '--can-bitrate', '500000', '--demo', 'preview'])
            self.assertEqual(result, 0, self.out.getvalue())
            self.assertIn(f'J2 重力补偿系数: {J2_GRAVITY_SCALE:.3f}', self.out.getvalue())
            self.assertIn('关节重力矩试算', self.out.getvalue())
            self.assertIn('相对竖直卡位的关节角度', self.out.getvalue())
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
        reference = np.array([int(row['position_u16']) for row in reference_rows()])
        reference[2] = J3_ALIGNED
        reference[4] = J5_ALIGNED
        q = (32768 + np.arange(1, 7) * 100 - reference) * 25 / 65535 * [1, 1, -1, 1, 1, 1]
        np.testing.assert_allclose(snap['q'], q)
        expected = ctrl.dynamics.compute_gravity(q).copy()
        expected[1] *= J2_GRAVITY_SCALE
        np.testing.assert_allclose(snap['tau'], expected, atol=1e-12)
        with self.assertRaises(RuntimeError):
            ctrl.send_torque_command(snap['tau'])
        with self.assertRaises(RuntimeError):
            ctrl.enable_motors()
        self.assertEqual({i for i, data in frames(bus)}, {0x7ff})

    def test_read_only_retries_only_missing_j5_before_polling_j6(self):
        bus, ctrl = self.controller()
        ctrl.get_current_state()
        j5 = ctrl.motors[4]
        previous = j5.get_state().timestamp
        receive = j5._on_can_frame
        dropped = False

        def drop_first_j5(frame_id, data, frame_type):
            nonlocal dropped
            if data[0] == 5 and not dropped:
                dropped = True
                return
            receive(frame_id, data, frame_type)

        with patch.object(j5, '_on_can_frame', side_effect=drop_first_j5):
            ctrl.get_current_state()
        self.assertGreater(j5.get_state().timestamp, previous)
        self.assertEqual(frames(bus), [(0x7ff, bytes([i, 0, 0xcc, 0, 0, 0, 0, 0]))
                                      for i in [1, 2, 3, 4, 5, 6, 1, 2, 3, 4, 5, 5, 6]])

    def test_read_only_persistent_loss_stops_without_reusing_previous_j5(self):
        bus, ctrl = self.controller()
        ctrl.get_current_state()
        with patch.object(ctrl.motors[4], '_on_can_frame'):
            ctrl.start_control('gravity')
            with self.assertRaisesRegex(TimeoutError, r'电机 \[5\] 反馈超时'):
                ctrl.wait_control(1)
        self.assertEqual([data[0] for _, data in frames(bus)[6:]], [1, 2, 3, 4, 5, 5])
        self.assertEqual({mid for mid, _ in frames(bus)}, {0x7ff})
        np.testing.assert_array_equal(ctrl.get_state_snapshot()['tau'], np.zeros(6))

    def test_interactive_menu_never_enables_before_start(self):
        with FakeCanable() as bus, patch('builtins.input', return_value='0'):
            result = rtc.main(['--can-adapter', 'slcan', '--can-port', bus.port,
                               '--demo', 'interactive', '--slcan-output-ids', '2'])
            self.assertEqual(result, 0, self.out.getvalue())
            self.assertTrue(bus.wait_for(lambda: len(bus.commands) == 4))
            self.assertEqual(bus.commands, [b'C', b'S8', b'O', b'C'])

    def test_cli_interrupt_reports_unconfirmed_disable(self):
        with FakeCanable() as bus:
            set_aligned_positions(bus)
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
            self.assertEqual(frames(bus)[-2:], [
                (2, bytes.fromhex('FFFFFFFFFFFFFFFD')),
                (0x7ff, bytes.fromhex('0200CC0000000000')),
            ])

    def test_selected_outputs_and_direction_on_the_wire(self):
        bus, ctrl = self.controller(2, 3)
        bus.positions[2] = int(reference_rows()[1]['position_u16']) - round(np.pi / 2 * 65535 / 25)
        bus.positions[3] = J3_ALIGNED + 300
        ctrl.start_control()
        self.assertTrue(bus.wait_for(lambda: len(frames(bus)) >= 24))
        ctrl.stop_control()
        ctrl.wait_control()
        self.assertFalse(bus.enabled)
        snap = ctrl.get_state_snapshot()
        tau = ctrl.dynamics.compute_gravity(snap['q']).copy()
        tau[1] *= J2_GRAVITY_SCALE
        np.testing.assert_allclose(snap['tau'][1:3], tau[1:3])
        commands = [(i, data) for i, data in frames(bus) if i != 0x7ff]
        self.assertEqual({i for i, data in commands}, {2, 3})
        for i, sign in [(2, 1), (3, -1)]:
            sent = [data for mid, data in commands if i == mid]
            self.assertEqual(sent[0], bytes.fromhex('FFFFFFFFFFFFFFFC'))
            self.assertEqual(sent[-1], bytes.fromhex('FFFFFFFFFFFFFFFD'))
            self.assertGreater(len(sent), 2)
            for data in sent[1:-1]:
                expected_position = bus.positions.get(i, 32768 + i * 100)
                self.assertAlmostEqual(int.from_bytes(data[:2], 'big'), expected_position, delta=1)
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

    def test_wrist_turn_mismatch_refuses_enable_without_wrapping(self):
        bus, ctrl = self.controller(1, 2, 3, 4, 5)
        for i, degrees in ((5, 365.579), (6, -724.536)):
            bus.positions[i] += round(np.deg2rad(degrees) * 65535 / 25)
        with self.assertRaisesRegex(RuntimeError, r'URDF 限位.*J5 365\.58'):
            ctrl.start_control('gravity')
        self.assertIn("只读关节 J6 为 -724.54°", self.out.getvalue())
        self.assertEqual(frames(bus), [(0x7ff, bytes([i, 0, 0xcc, 0, 0, 0, 0, 0]))
                                      for i in range(1, 7)])
        self.assertFalse(bus.enabled)

    def test_feedback_only_wrist_preserves_turns_and_never_receives_control(self):
        bus, ctrl = self.controller(1, 2, 3, 4, 5)
        bus.positions[6] -= round(np.deg2rad(724.536) * 65535 / 25)
        ctrl.start_control('gravity')
        self.assertTrue(bus.wait_for(lambda: len(frames(bus)) >= 18))
        ctrl.stop_control()
        ctrl.wait_control()
        self.assertAlmostEqual(np.rad2deg(ctrl.get_state_snapshot()['q'][5]), -724.536, places=2)
        self.assertFalse(any(mid == 6 for mid, _ in frames(bus)))
        self.assertFalse(bus.enabled)

    def test_wrist_crossing_limit_stops_before_next_torque_and_retains_both_errors(self):
        bus, ctrl = self.controller(1, 2, 3, 4, 5)
        ctrl.enable_motors()
        bus.positions[5] += round(np.deg2rad(365.579) * 65535 / 25)
        with patch.object(ctrl.motors[1], 'disable', return_value=False):
            ctrl.start_control('gravity')
            with self.assertRaisesRegex(RuntimeError, r'控制循环失败.*J5.*无法确认失能.*仍为使能 \[2\]'):
                ctrl.wait_control(1)
        self.assertEqual(bus.enabled, {2})
        # Only the first control sweep completed before the changed position was read.
        self.assertEqual([i for i, data in frames(bus) if i != 0x7ff and data[:6] != b'\xff' * 6],
                         [1, 2, 3, 4, 5])

    def test_partial_enable_failure_cleans_up_only_requested_axes(self):
        bus, ctrl = self.controller(2, 3, 4)
        with patch.object(ctrl.motors[2], 'enable', return_value=False):
            with self.assertRaisesRegex(OSError, '发送失败'):
                ctrl.start_control()
        self.assertFalse(bus.enabled)
        self.assertEqual([i for i, data in frames(bus) if i != 0x7ff], [2, 2, 3])

    def test_lost_enable_ack_stops_before_next_axis_and_reports_both_failures(self):
        bus, ctrl = self.controller(1, 2, 3, 4, 5)
        j2, j4 = ctrl.motors[1], ctrl.motors[3]
        receive2, receive4 = j2._on_can_frame, j4._on_can_frame

        def drop_enable(frame_id, data, frame_type):
            if frame_id == 0 and data[0] == 0x14:
                return
            receive4(frame_id, data, frame_type)

        def drop_disable_and_readback(frame_id, data, frame_type):
            if frame_id == 0 and data[0] == 2 and j2.get_state().enabled:
                return
            receive2(frame_id, data, frame_type)

        with patch.object(j4, '_on_can_frame', side_effect=drop_enable), \
                patch.object(j2, '_on_can_frame', side_effect=drop_disable_and_readback):
            with self.assertRaisesRegex(RuntimeError, r'使能阶段失败.*\[4\].*无法确认失能.*\[2\]'):
                ctrl.start_control('gravity')
        self.assertEqual(frames(bus)[6:], [
            *((i, bytes.fromhex('FFFFFFFFFFFFFFFC')) for i in range(1, 5)),
            *((i, bytes.fromhex('FFFFFFFFFFFFFFFD')) for i in range(1, 5)),
            (0x7ff, bytes.fromhex('0200CC0000000000')),
        ])

    def test_lost_disable_ack_confirmed_only_by_fresh_status(self):
        bus, ctrl = self.controller(1, 2, 3, 4, 5)
        ctrl.enable_motors()
        j2 = ctrl.motors[1]
        receive = j2._on_can_frame
        dropped = False

        def drop_first_disabled(frame_id, data, frame_type):
            nonlocal dropped
            if frame_id == 0 and data[0] == 2 and not dropped:
                dropped = True
                return
            receive(frame_id, data, frame_type)

        with patch.object(j2, '_on_can_frame', side_effect=drop_first_disabled):
            ctrl.disable_motors()
        self.assertFalse(j2.get_state().enabled)
        self.assertEqual(frames(bus)[12:], [
            *((i, bytes.fromhex('FFFFFFFFFFFFFFFD')) for i in range(1, 6)),
            (0x7ff, bytes.fromhex('0200CC0000000000')),
        ])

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
            self.assertEqual(req.call_count, 3)  # Preflight, enable, first tick. No retry.
        self.assertFalse(bus.enabled)
        self.assertEqual(len([i for i, data in frames(bus) if i == 2]), 3)

    def test_gravity_j5_feedback_loss_disables_all_five_outputs_without_retry(self):
        outputs = (1, 2, 3, 4, 5)
        bus, ctrl = self.controller(*outputs)
        j5 = ctrl.motors[4]
        receive = j5._on_can_frame

        def lose_j5_mit_reply(frame_id, data, frame_type):
            # Let preflight, enable and disable through. Lose the first MIT reply.
            if frame_id == 0 and data[0] == 0x15 and j5.get_state().enabled:
                return
            receive(frame_id, data, frame_type)

        with patch.object(j5, '_on_can_frame', side_effect=lose_j5_mit_reply):
            ctrl.start_control('gravity')
            with self.assertRaisesRegex(TimeoutError, r'电机 \[5\] 反馈超时'):
                ctrl.wait_control(1)
        self.assertFalse(bus.enabled)
        commands = [(mid, data) for mid, data in frames(bus) if mid != 0x7ff]
        self.assertEqual([mid for mid, _ in commands], list(outputs) * 3)
        for _, data in commands[-5:]:
            self.assertEqual(data, bytes.fromhex('FFFFFFFFFFFFFFFD'))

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
        # Abort at the first missing response. Never send the rest of the sweep.
        self.assertEqual(frames(bus), [(0x7ff, bytes.fromhex('0100CC0000000000'))])

    def test_failing_send_stops_loop_and_disables(self):
        bus, ctrl = self.controller(2, 3)
        with patch.object(ctrl.motors[1], 'control_mit', return_value=False):
            ctrl.start_control()
            with self.assertRaisesRegex(OSError, '发送失败'):
                ctrl.wait_control(1.0)
        self.assertFalse(bus.enabled)


if __name__ == "__main__":
    unittest.main()
