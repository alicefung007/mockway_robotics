"""Offline tests. Every serial port opened here is a newly created PTY."""
import contextlib
import io
import os
import pty
import select
import sys
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import canable_check
from dm_motor_driver import DMMotor, MotorError, MotorType
from slcan_adapter import SlcanAdapter, decode_frame, encode_frame


class FakeCanable:
    def __init__(self):
        self.master, self.slave = pty.openpty()
        self.port = os.ttyname(self.slave)
        self.commands = []
        self.stop = threading.Event()
        self.reader = threading.Thread(target=self.run, daemon=True)
        self.version = b"canable2-fw v1.0\r"
        self.open_reply = b"\r"
        self.respond = True
        self.enabled = set()
        self.positions = {}

    def __enter__(self):
        self.reader.start()
        return self

    def __exit__(self, *args):
        self.stop.set()
        self.reader.join(1)
        os.close(self.slave)
        os.close(self.master)

    def run(self):
        buf = b""
        while not self.stop.is_set():
            if not select.select([self.master], [], [], 0.02)[0]:
                continue
            buf += os.read(self.master, 4096)
            while b"\r" in buf:
                line, _, buf = buf.partition(b"\r")
                self.commands.append(line)
                if line == b"V":
                    os.write(self.master, self.version)
                elif line == b"O":
                    os.write(self.master, self.open_reply)
                elif line.startswith(b"t") and self.respond:
                    if line.startswith(b"t7FF8"):
                        motor = int(line[5:7], 16)
                    else:
                        motor = int(line[1:4], 16)
                        if line[5:] == b"FFFFFFFFFFFFFFFC":
                            self.enabled.add(motor)
                        elif line[5:] == b"FFFFFFFFFFFFFFFD":
                            self.enabled.discard(motor)
                    status = motor + (16 if motor in self.enabled else 0)
                    position = self.positions.get(motor, 32768 + motor * 100)
                    reply = f"t0008{status:02x}{position:04x}7ff7ff191a\r".encode()
                    # Other bus traffic, split feedback and optional timestamp.
                    os.write(self.master, b"z\rT000000010\rt7FE801FFFFFF00000000\r" + reply[:8])
                    time.sleep(0.001)
                    os.write(self.master, reply[8:-1] + b"000f\r")

    def wait_for(self, test, timeout=1.0):
        deadline = time.monotonic() + timeout
        while not test() and time.monotonic() < deadline:
            time.sleep(0.005)
        return test()


class TestSlcan(unittest.TestCase):
    def cli(self, fake, *args):
        out = io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(out):
            result = canable_check.main(["--port", fake.port, *args])
        return result, out.getvalue()

    def test_frames(self):
        self.assertEqual(encode_frame(0x7FF, bytes.fromhex("0100cc0000000000")), b"t7FF80100CC0000000000\r")
        self.assertEqual(decode_frame(b"t1af2CAFE1234"), (0x1af, bytes.fromhex("cafe")))
        self.assertEqual(decode_frame(b"t0000"), (0, b""))
        for line in (b"t800001", b"t1239", b"t1232FF", b"t1231XX", b"T000001230", b"t1238FF", b"r0018"):
            self.assertIsNone(decode_frame(line))
        with self.assertRaises(ValueError):
            encode_frame(0x800, b"")
        with self.assertRaises(ValueError):
            encode_frame(0, bytes(9))

    def test_usb_only(self):
        with FakeCanable() as fake:
            code, out = self.cli(fake)
            self.assertEqual(code, 0, out)
            self.assertIn("canable2-fw", out)
            self.assertEqual(fake.commands, [b"V"])

    def test_detect_known_adapter_among_other_devices(self):
        with FakeCanable() as fake:
            known = Mock(vid=0xAD50, pid=0x60C4, device=fake.port, description="USB CDC")
            other = Mock(vid=0x1234, pid=0x1234, device="unrelated", description="USB UART")
            with patch("canable_check.usb_ports", return_value=[other, known]), contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(canable_check.main([]), 0)
            self.assertEqual(fake.commands, [b"V"])

    def test_ambiguous_ports_not_opened(self):
        ports = [Mock(vid=0, pid=0, device=name, description="CANable") for name in ("first", "second")]
        with patch("canable_check.usb_ports", return_value=ports), patch("sys.stdin.isatty", return_value=False), \
                patch("canable_check.query_version") as probe, contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(canable_check.main([]), 1)
            probe.assert_not_called()

    def test_version_error_is_not_a_success(self):
        with FakeCanable() as fake:
            fake.version = b"ERR\r"
            self.assertEqual(self.cli(fake)[0], 1)

    def test_version_silence(self):
        with FakeCanable() as fake:
            fake.version = b""
            self.assertEqual(self.cli(fake)[0], 2)
            self.assertEqual(fake.commands, [b"V"])

    def test_monitor(self):
        with FakeCanable() as fake:
            fake.open_reply = b"\rt1232CAFE\rt4011FF000A\r"
            code, out = self.cli(fake, "--monitor", "--bitrate", "500000", "--seconds", "0.2")
            self.assertEqual(code, 0, out)
            self.assertIn("2 个标准数据帧", out)
            self.assertTrue(fake.wait_for(lambda: len(fake.commands) == 4))
            self.assertEqual(fake.commands, [b"C", b"S6", b"O", b"C"])

    def test_rejection(self):
        with FakeCanable() as fake:
            fake.open_reply = b"\a"
            self.assertEqual(self.cli(fake, "--monitor", "--seconds", "0.2")[0], 1)

    def test_motor_status_only(self):
        with FakeCanable() as fake:
            code, out = self.cli(fake, "--motor", "1")
            self.assertEqual(code, 0, out)
            self.assertIn("MOS 25", out)
            self.assertTrue(fake.wait_for(lambda: len(fake.commands) == 5))
            self.assertEqual(fake.commands, [b"C", b"S8", b"O", b"t7FF80100CC0000000000", b"C"])

    def test_wrong_master(self):
        with FakeCanable() as fake:
            self.assertEqual(self.cli(fake, "--motor", "1", "--master-id", "6", "--seconds", "0.2")[0], 2)

    def test_dm4340_mit_velocity_mapping(self):
        for motor_id in (2, 3):
            bus = Mock()
            motor = DMMotor(bus, motor_id, 0, MotorType.DM4340)
            for velocity, code in ((-10, 0), (-5, 1023), (5, 3071), (10, 4095)):
                with self.subTest(motor=motor_id, velocity=velocity):
                    motor.control_mit(p_des=0, v_des=velocity, kp=0, kd=0, t_ff=0)
                    _, data = bus.send_can_frame.call_args[0]
                    self.assertEqual((data[2] << 4) | (data[3] >> 4), code)
                    feedback = bytes([motor_id, 0x80, 0, code >> 4, (code & 15) << 4, 0, 25, 25])
                    motor._on_can_frame(0, feedback, 0)
                    self.assertAlmostEqual(motor.get_state().velocity, velocity, delta=20 / 4095)

    def test_feedback_filter(self):
        motor = DMMotor(Mock(), 1, 0)
        motor._on_can_frame(0, bytes.fromhex("027FFF7FF7FF1919"), 0)
        motor._on_can_frame(0, b"\x01", 0)
        self.assertFalse(motor.get_state().timestamp)
        motor._on_can_frame(0, bytes.fromhex("F17FFF7FF7FF1919"), 0)
        self.assertEqual(motor.get_state().error, MotorError.UNKNOWN)

    def test_gui_does_not_take_over_enabled_motor(self):
        from motor_gui import MotorControlGUI
        with FakeCanable() as fake:
            fake.enabled.add(1)
            gui = MotorControlGUI.__new__(MotorControlGUI)
            gui.can_adapter = SlcanAdapter(fake.port)
            gui.motor = DMMotor(gui.can_adapter)
            gui.interpolation_running = True
            gui.enabled = False
            gui.connected = True
            gui.can_adapter.open()
            loop = threading.Thread(target=gui._interpolation_loop)
            loop.start()
            try:
                self.assertTrue(fake.wait_for(lambda: gui.motor.get_state().enabled))
                with patch("motor_gui.messagebox.showerror") as error:
                    gui.toggle_enable()
                    error.assert_called_once()
                time.sleep(0.26)
            finally:
                gui.interpolation_running = False
                loop.join(1)
                gui.can_adapter.close()
            self.assertFalse(gui.enabled)
            self.assertEqual(set(c for c in fake.commands if c.startswith(b"t")), {b"t7FF80100CC0000000000"})


if __name__ == "__main__":
    unittest.main()
