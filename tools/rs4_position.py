"""Send one DJI R SDK position command via Linux SocketCAN (§2.3.4.1)."""

import argparse
import secrets
import socket
import struct
import subprocess
import time

TX, RX = 0x223, 0x222
CAN_FRAME = struct.Struct("=IB3x8s")


def crc(data, initial, polynomial):
    """Reflected DJI R SDK checksum, with no final XOR."""
    value = initial
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ (polynomial if value & 1 else 0)
    return value


def header_crc(data):
    return struct.pack("<H", crc(data, 0x3AA3, 0xA001))


def packet_crc(data):
    return struct.pack("<I", crc(data, 0x3AA3, 0xEDB88320))


def tenths(value, low, high):
    if not low <= value <= high or not (value * 10).is_integer():
        raise ValueError(f"{value} must be in [{low}, {high}] in steps of 0.1")
    return int(value * 10)


def position_packet(sequence, yaw=None, roll=None, pitch=None, seconds=2.0, relative=False):
    control = 0 if relative else 1  # Bits 1–3 disable individual axes.
    angles = []
    for bit, angle in enumerate((yaw, roll, pitch), start=1):
        if angle is None:
            control |= 1 << bit
            angles.append(0)
        else:
            angles.append(tenths(float(angle), -180, 180))
    if control & 14 == 14:
        raise ValueError("specify at least one of --yaw, --roll or --pitch")
    duration = tenths(float(seconds), 0.1, 25.5)
    data = struct.pack("<BBhhhBB", 0x0E, 0, *angles, control, duration)
    return command_packet(sequence, data)


def command_packet(sequence, data):
    header = struct.pack("<BHB4xH", 0xAA, 16 + len(data), 3, sequence)
    packet = header + header_crc(header) + data
    return packet + packet_crc(packet)


def wait_reply(bus, sequence, timeout, command=b"\x0e\x00"):
    size = 8 if command == b"\x0e\x02" else 1
    deadline = time.monotonic() + timeout
    buffer = bytearray()
    while (remaining := deadline - time.monotonic()) > 0:
        bus.settimeout(remaining)
        can_id, dlc, data = CAN_FRAME.unpack(bus.recv(CAN_FRAME.size))
        if can_id != RX:
            continue
        buffer.extend(data[:dlc])
        # RS 4 Pro echoes CmdSet/CmdID before status. Older SDK docs omit them.
        while len(buffer) >= 16 + size:
            length = buffer[1]
            if (buffer[0] != 0xAA or length not in (16 + size, 18 + size) or buffer[2]
                    or not buffer[3] & 0x20 or buffer[8:10] != sequence
                    or buffer[10:12] != header_crc(buffer[:10])):
                del buffer[0]
                continue
            if len(buffer) < length:
                break
            packet = buffer[:length]
            if (packet[-4:] == packet_crc(packet[:-4])
                    and (length == 16 + size or packet[12:14] == command)):
                return packet[-5] if size == 1 else bytes(packet[-12:-4])
            del buffer[0]
    raise TimeoutError


def send(interface, packet, seconds):
    link = subprocess.check_output(
        ["ip", "-details", "link", "show", "dev", interface], text=True
    )
    if "LISTEN-ONLY" in link:
        raise ValueError(f"{interface} is listen-only. See tools/README.md.")
    if "bitrate 1000000 " not in link or "BUS-OFF" in link:
        raise ValueError(f"check {interface} bus state and bitrate (1 Mbps required)")
    with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as bus:
        bus.bind((interface,))
        for offset in range(0, len(packet), 8):
            chunk = packet[offset:offset + 8]
            bus.send(CAN_FRAME.pack(TX, len(chunk), chunk))
        try:
            reply = wait_reply(bus, packet[8:10], seconds + 1, packet[12:14])
        except (TimeoutError, socket.timeout):
            raise TimeoutError("No valid DJI reply. Motion may have occurred.") from None
    status = reply if isinstance(reply, int) else reply[0]
    if status:
        errors = {1: "parse error", 2: "execution failed"}
        raise ValueError(f"DJI status 0x{status:02x}: {errors.get(status, 'unknown error')}")
    if isinstance(reply, bytes):
        if reply[1] != packet[14]:
            raise ValueError("Angle data unavailable or wrong type")
        angles = tuple(v / 10 for v in struct.unpack("<hhh", reply[2:]))
        print("yaw %.1f, roll %.1f, pitch %.1f degrees" % angles)
        return angles
    print("Gimbal acknowledged the command. Position unverified.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for axis in ("yaw", "roll", "pitch"):
        parser.add_argument("--" + axis, type=float, help="absolute degrees, omitted axes ignored")
    parser.add_argument("--relative", action="store_true", help="use incremental angles")
    parser.add_argument("--seconds", type=float, default=2.0, help="duration (default 2 s)")
    parser.add_argument("--interface", default="can0")
    parser.add_argument("--send", action="store_true", help="move the gimbal (default preview only)")
    parser.add_argument("--read", choices=["attitude", "joint"], help="query angles without moving")
    args = parser.parse_args()
    if args.read and (args.send or any(v is not None for v in (args.yaw, args.roll, args.pitch))):
        parser.error("--read cannot be combined with movement")
    try:
        if args.read:
            kind = 1 if args.read == "attitude" else 2
            send(args.interface, command_packet(secrets.randbits(16), bytes([14, 2, kind])), 0)
            return
        packet = position_packet(secrets.randbits(16), args.yaw, args.roll, args.pitch, args.seconds, args.relative)
        if args.send:
            send(args.interface, packet, args.seconds)
        else:
            print(f"Preview only, {args.interface} ID 0x{TX:x}: {packet.hex(' ')}")
    except (ValueError, OSError, subprocess.CalledProcessError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
