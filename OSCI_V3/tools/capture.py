"""Recibe y valida tramas binarias del AD7606; guarda un CSV."""

import argparse
import csv
import struct
import time

import serial


MAGIC = b"\x5a\xa5"  # 0xA55A little-endian
FRAME = struct.Struct("<HI8hiiIIH")
SAMPLE_RATE_HZ = 10_000
ENCODER_COUNTS_PER_REV = 600 * 4


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for value in data:
        crc ^= value << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def read_frame(port: serial.Serial):
    while True:
        if port.read(1) != MAGIC[:1]:
            continue
        if port.read(1) != MAGIC[1:]:
            continue
        remainder = port.read(FRAME.size - 2)
        if len(remainder) != FRAME.size - 2:
            continue
        raw = MAGIC + remainder
        values = FRAME.unpack(raw)
        if crc16_ccitt(raw[2:-2]) == values[-1]:
            return values


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("port", help="Puerto de la Pico, por ejemplo COM5")
    parser.add_argument("-o", "--output", default="ad7606.csv")
    parser.add_argument("-n", "--samples", type=int, default=200_000)
    args = parser.parse_args()

    with serial.Serial(args.port, 2_000_000, timeout=1) as port, open(
        args.output, "w", newline="", encoding="utf-8"
    ) as output:
        writer = csv.writer(output)
        writer.writerow([
            "sequence", "time_s", *(f"ch{i}" for i in range(1, 9)),
            "encoder_count", "encoder_revolutions",
            "hx711_raw",
            "busy_timeouts", "buffer_overflows"
        ])
        start = time.perf_counter()
        for index in range(args.samples):
            values = read_frame(port)
            _, sequence, *tail = values
            channels = tail[:8]
            encoder_count = tail[8]
            hx711_raw = tail[9]
            busy_timeouts, buffer_overflows = tail[10:12]
            writer.writerow([
                sequence, sequence / SAMPLE_RATE_HZ, *channels,
                encoder_count, encoder_count / ENCODER_COUNTS_PER_REV,
                hx711_raw,
                busy_timeouts, buffer_overflows
            ])
            if index and index % 20_000 == 0:
                elapsed = time.perf_counter() - start
                print(
                    f"{index} muestras, {index / elapsed:.0f} muestras/s, "
                    f"timeouts BUSY={busy_timeouts}, buffer lleno={buffer_overflows}"
                )


if __name__ == "__main__":
    main()
