#!/usr/bin/env python3
"""
ESP32-S3 6-Axis IMU DAQ Receiver & Parser
Supports:
  1) Wi-Fi UDP live reception:  python imu_receiver.py udp --port 5005
  2) USB Serial live reception: python imu_receiver.py serial --dev COM5 --baud 921600
  3) Local binary file to CSV:  python imu_receiver.py file --input imu_10.bin --out imu_10.csv
"""

import argparse
import csv
import socket
import struct
import sys
import time

FRAME_SIZE = 32
FRAME_MAGIC = b"\xAA\x55"
FRAME_FMT = "<2sHQhhh hhhHHI".replace(" ", "")


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def parse_frame(raw: bytes):
    if len(raw) != FRAME_SIZE or raw[:2] != FRAME_MAGIC:
        return None
    fields = struct.unpack(FRAME_FMT, raw)
    _, seq, ts_us, gx, gy, gz, ax, ay, az, flags, crc_rx, _ = fields
    if crc16_ccitt(raw[:26]) != crc_rx:
        return None
    return (seq, ts_us, gx, gy, gz, ax, ay, az, flags)


class StreamStats:
    def __init__(self):
        self.frames = 0
        self.bad_crc = 0
        self.drops = 0
        self.last_seq = None
        self.t0 = time.time()

    def update(self, seq: int):
        if self.last_seq is not None:
            expected = (self.last_seq + 1) & 0xFFFF
            if seq != expected:
                self.drops += (seq - expected) & 0xFFFF
        self.last_seq = seq
        self.frames += 1

        now = time.time()
        if now - self.t0 >= 1.0:
            rate = self.frames / (now - self.t0)
            print(f"[STATS] rate={rate:.1f} Hz | drops={self.drops} | bad_crc={self.bad_crc}")
            self.frames = 0
            self.t0 = now


def run_udp(port: int, csv_out: str | None):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", port))
    print(f"Listening UDP on 0.0.0.0:{port} ...")

    stats = StreamStats()
    writer = None
    fp = open(csv_out, "w", newline="") if csv_out else None
    if fp:
        writer = csv.writer(fp)
        writer.writerow(["seq", "timestamp_us", "gx", "gy", "gz", "ax", "ay", "az", "flags"])

    try:
        while True:
            data, _ = sock.recvfrom(4096)
            for off in range(0, len(data) - FRAME_SIZE + 1, FRAME_SIZE):
                parsed = parse_frame(data[off : off + FRAME_SIZE])
                if parsed is None:
                    stats.bad_crc += 1
                    continue
                stats.update(parsed[0])
                if writer:
                    writer.writerow(parsed)
    except KeyboardInterrupt:
        print("Stopped.")
    finally:
        if fp:
            fp.close()


def run_serial(dev: str, baud: int, csv_out: str | None):
    try:
        import serial
    except ImportError:
        print("pyserial is required: pip install pyserial", file=sys.stderr)
        sys.exit(1)

    ser = serial.Serial(dev, baud, timeout=0.1)
    print(f"Listening Serial {dev} @ {baud} ...")

    stats = StreamStats()
    buf = bytearray()
    writer = None
    fp = open(csv_out, "w", newline="") if csv_out else None
    if fp:
        writer = csv.writer(fp)
        writer.writerow(["seq", "timestamp_us", "gx", "gy", "gz", "ax", "ay", "az", "flags"])

    try:
        while True:
            chunk = ser.read(512)
            if not chunk:
                continue
            buf.extend(chunk)
            while len(buf) >= FRAME_SIZE:
                idx = buf.find(FRAME_MAGIC)
                if idx < 0:
                    buf.clear()
                    break
                if idx > 0:
                    del buf[:idx]
                if len(buf) < FRAME_SIZE:
                    break
                parsed = parse_frame(bytes(buf[:FRAME_SIZE]))
                if parsed is None:
                    stats.bad_crc += 1
                    del buf[:2]
                    continue
                del buf[:FRAME_SIZE]
                stats.update(parsed[0])
                if writer:
                    writer.writerow(parsed)
    except KeyboardInterrupt:
        print("Stopped.")
    finally:
        ser.close()
        if fp:
            fp.close()


def run_file(inp: str, out: str):
    with open(inp, "rb") as f:
        data = f.read()

    valid = 0
    bad = 0
    with open(out, "w", newline="") as fp:
        writer = csv.writer(fp)
        writer.writerow(["seq", "timestamp_us", "gx", "gy", "gz", "ax", "ay", "az", "flags"])
        for off in range(0, len(data) - FRAME_SIZE + 1, FRAME_SIZE):
            parsed = parse_frame(data[off : off + FRAME_SIZE])
            if parsed is None:
                bad += 1
            else:
                valid += 1
                writer.writerow(parsed)

    print(f"Converted {inp} -> {out} (valid={valid}, bad={bad})")


def main():
    p = argparse.ArgumentParser(description="ESP32-S3 IMU DAQ Receiver")
    sub = p.add_subparsers(dest="mode", required=True)

    p_udp = sub.add_parser("udp", help="Receive live UDP stream")
    p_udp.add_argument("--port", type=int, default=5005)
    p_udp.add_argument("--out", type=str, default=None, help="Optional CSV output path")

    p_ser = sub.add_parser("serial", help="Receive live USB serial stream")
    p_ser.add_argument("--dev", type=str, required=True)
    p_ser.add_argument("--baud", type=int, default=921600)
    p_ser.add_argument("--out", type=str, default=None, help="Optional CSV output path")

    p_file = sub.add_parser("file", help="Parse local .bin file to CSV")
    p_file.add_argument("--input", type=str, required=True)
    p_file.add_argument("--out", type=str, required=True)

    args = p.parse_args()
    if args.mode == "udp":
        run_udp(args.port, args.out)
    elif args.mode == "serial":
        run_serial(args.dev, args.baud, args.out)
    elif args.mode == "file":
        run_file(args.input, args.out)


if __name__ == "__main__":
    main()
