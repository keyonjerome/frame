import unittest
from unittest.mock import Mock

from tools import rs4_position as rs


class PositionTests(unittest.TestCase):
    def test_dji_figure_35(self):
        self.assertEqual(rs.position_packet(0x1122, 3.2, 4.8, 6.4), bytes.fromhex(
            "AA 1A 00 03 00 00 00 00 22 11 A2 42 0E 00 20 00 30 00 40 00 01 14 7B 40 97 BE"
        ))

    def test_pitch_only(self):
        self.assertEqual(rs.position_packet(1, pitch=-5)[14:22],
                         bytes.fromhex("00 00 00 00 ce ff 07 14"))

    def test_invalid(self):
        for args in ({}, dict(yaw=181), dict(roll=0.01), dict(yaw=0, seconds=26)):
            with self.assertRaises(ValueError):
                rs.position_packet(1, **args)

    def test_reply(self):
        header = bytes.fromhex("aa 11 00 23 00 00 00 00 22 11")
        reply = header + rs.header_crc(header) + b"\x02"
        reply += rs.packet_crc(reply)
        bus = Mock()
        bus.recv.side_effect = [
            rs.CAN_FRAME.pack(rs.RX, len(chunk), chunk)
            for chunk in (reply[:8], reply[8:16], reply[16:])
        ]
        self.assertEqual(rs.wait_reply(bus, header[8:], 1), 2)

    def test_rs4_live_capture(self):
        bus = Mock()
        bus.recv.side_effect = [
            rs.CAN_FRAME.pack(rs.RX, len(chunk), chunk)
            for chunk in map(bytes.fromhex, (
                "AA 13 00 20 00 00 00 00",
                "5A 7B 78 FF 0E 00 00 01",
                "80 08 F6",
            ))
        ]
        self.assertEqual(rs.wait_reply(bus, b"\x5a\x7b", 1), 0)

    def test_relative_yaw(self):
        self.assertEqual(rs.position_packet(0x4238, yaw=8, relative=True)[20:],
                         bytes.fromhex("0C 14 A3 CE 19 CA"))
        with self.assertRaises(ValueError):
            rs.position_packet(1, relative=True)

    def test_attitude_capture(self):
        bus = Mock()
        bus.recv.side_effect = [
            rs.CAN_FRAME.pack(rs.RX, len(chunk), chunk)
            for chunk in map(bytes.fromhex, (
                "AA 1A 00 20 00 00 00 00", "F3 36 AC CA 0E 02 00 01",
                "75 FC 2B 02 49 00 5D ED", "53 86",
            ))
        ]
        reply = rs.wait_reply(bus, bytes.fromhex("F3 36"), 1, bytes([14, 2]))
        self.assertEqual(rs.struct.unpack("<BBhhh", reply), (0, 1, -907, 555, 73))
