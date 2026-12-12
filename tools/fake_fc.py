#!/usr/bin/env python3
"""Emulate the FC end of the RF link on a pseudo-terminal, to try rf_tuner without hardware.

    python3 fake_fc.py [--hz 50] [--loss 0.02] [--local-freq 2400] [--hotplug]
    # prints the /dev/pts/N to open in rf_tuner

Speaks the protocol in Core/Inc/fc_rftlm.h: sends telemetry (motor pulses, roll/pitch/yaw)
and the rate PID, answers GET_PID / SET_PID / GET_DEVICES like rf_link.c does.
Also plays the ESP32 + nRF24 USB bridge (STM32H750-board/tools/esp32_nrf_bridge): answers
"AT?" and "AT+FREQ=2.xxxG"; telemetry only gets through while the bridge is tuned to the FC's
frequency (--remote-freq, default 2476 MHz = nRF24 channel 76).
--hotplug plugs/unplugs a BMM150 compass every 6 s to show the FC-side rescan.
Standard library only.
"""
import argparse
import math
import os
import select
import struct
import time
import tty

SYNC = b"\xA5\x5A"
TLM, PID, ACK, SET_PID, GET_PID = 0x01, 0x02, 0x03, 0x10, 0x11
DEVICES, NRFCFG, GET_DEVICES = 0x04, 0x05, 0x12
# fc_devscan.h kinds used here
DEV_ICM42688P, DEV_BMM150, DEV_BMP280 = 1, 14, 21


def crc16(data, crc=0xFFFF):
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def frame(typ, payload):
    body = bytes([typ, len(payload)]) + payload
    return SYNC + body + struct.pack("<H", crc16(body))


class Decoder:
    def __init__(self):
        self.buf = bytearray()

    def push(self, data):
        self.buf += data
        out = []
        while True:
            i = self.buf.find(SYNC)
            if i < 0:
                del self.buf[:-1]
                return out
            del self.buf[:i]
            if len(self.buf) < 4:
                return out
            n = self.buf[3]
            if n > 32:
                del self.buf[:1]
                continue
            if len(self.buf) < 6 + n:
                return out
            body, (crc,) = bytes(self.buf[2:4 + n]), struct.unpack("<H", self.buf[4 + n:6 + n])
            if crc16(body) == crc:
                out.append((body[0], body[2:]))
                del self.buf[:6 + n]
            else:
                del self.buf[:1]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--hz", type=float, default=50.0)
    ap.add_argument("--loss", type=float, default=0.0, help="fraction of telemetry frames to drop (RF loss)")
    ap.add_argument("--remote-freq", type=int, default=2476, help="FC radio frequency, MHz")
    ap.add_argument("--local-freq", type=int, default=None, help="PC radio start frequency (default: same as FC)")
    ap.add_argument("--hotplug", action="store_true")
    args = ap.parse_args()
    local_freq = args.local_freq or args.remote_freq
    addr = bytes([0xD7, 0x0E, 0x24, 0xC3, 0x5A])   # NRF24_DEFAULT_ADDR

    def devices(now):
        d = [(1, 0, 0x47, DEV_ICM42688P), (2, 0, 0x47, DEV_ICM42688P), (0, 0x76, 0x58, DEV_BMP280)]
        if not args.hotplug or int(now / 6) % 2 == 0:
            d.append((0, 0x10, 0x32, DEV_BMM150))
        return d

    def send_devices(now):
        d = devices(now)
        os.write(master, frame(DEVICES, bytes([len(d), len(d)]) + b"".join(bytes(e) for e in d)))
        os.write(master, frame(NRFCFG, struct.pack("<BHHI", 7, args.remote_freq, 1000, 0) + addr + addr))

    text = bytearray()

    master, slave = os.openpty()
    tty.setraw(slave)
    print(f"fake FC on {os.ttyname(slave)}  (open it in rf_tuner, any baud)", flush=True)
    pid = [[0.15, 0.2, 0.003], [0.15, 0.2, 0.003], [0.2, 0.1, 0.0]]
    dec = Decoder()
    seq, t0, next_tlm, next_pid, axis_rr = 0, time.monotonic(), 0.0, 0.0, 0
    rnd = 12345
    last_dev_count, next_dev = -1, 0.0
    while True:
        now = time.monotonic() - t0
        r, _, _ = select.select([master], [], [], 0.002)
        if r:
            data = os.read(master, 256)
            text.extend(data)
            while b"\n" in text:   # AT commands go to the PC radio, never over the air
                line, _, rest = bytes(text).partition(b"\n")
                text = bytearray(rest)
                line = line.strip().decode("latin1", "replace")
                if line.upper() == "AT?":
                    os.write(master, (f"BAUD=115200\r\nRATE=1000Kbps\r\nRX_ADDR=0xD7,0x0E,0x24,0xC3,0x5A\r\n"
                                      f"TX_ADDR=0xD7,0x0E,0x24,0xC3,0x5A\r\nFreq={local_freq / 1000:.3f}GHz\r\n").encode())
                elif line.upper().startswith("AT+FREQ="):
                    try:
                        local_freq = round(float(line[8:].rstrip("Gg")) * 1000)
                        os.write(master, b"OK\r\n")
                    except ValueError:
                        os.write(master, b"ERROR\r\n")
            if len(text) > 512:
                del text[:-64]
            for typ, p in dec.push(data):
                if typ == GET_DEVICES and local_freq == args.remote_freq:
                    send_devices(now)
                elif typ == GET_PID:
                    for a in range(3):
                        os.write(master, frame(PID, struct.pack("<Bfff", a, *pid[a])))
                elif typ == SET_PID and len(p) == 13:
                    a, kp, ki, kd = struct.unpack("<Bfff", p)
                    ok = all(math.isfinite(g) and 0.0 <= g <= 10.0 for g in (kp, ki, kd))
                    status = 2 if a > 2 else (0 if ok else 1)
                    if status == 0:
                        pid[a] = [kp, ki, kd]
                    os.write(master, frame(ACK, bytes([SET_PID, status, a])))
        if now >= next_tlm:
            next_tlm += 1.0 / args.hz
            roll = 10 * math.sin(2 * math.pi * 0.5 * now)
            pitch = 6 * math.sin(2 * math.pi * 0.3 * now + 1)
            yaw = ((20 * now + 180) % 360) - 180
            base = 1450 + 50 * math.sin(2 * math.pi * 0.2 * now)
            pulses = [int(base - 8 * roll + 8 * pitch), int(base + 8 * roll - 8 * pitch),
                      int(base + 8 * roll + 8 * pitch), int(base - 8 * roll - 8 * pitch)]
            payload = struct.pack("<HI4H3hB", seq & 0xFFFF, int(now * 1000), *pulses,
                                  int(roll * 100), int(pitch * 100), int(yaw * 100), 0x03)
            seq += 1
            rnd = (rnd * 1103515245 + 12345) & 0x7FFFFFFF
            if rnd / 0x7FFFFFFF >= args.loss and local_freq == args.remote_freq:
                os.write(master, frame(TLM, payload))
        if now >= next_pid:
            next_pid += 1.0 / 3
            if local_freq == args.remote_freq:
                os.write(master, frame(PID, struct.pack("<Bfff", axis_rr, *pid[axis_rr])))
            axis_rr = (axis_rr + 1) % 3
        plugged = len(devices(now))
        if plugged != last_dev_count or now >= next_dev:   # FC reports a change at once, else every 5 s
            last_dev_count, next_dev = plugged, now + 5.0
            if local_freq == args.remote_freq:
                send_devices(now)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
