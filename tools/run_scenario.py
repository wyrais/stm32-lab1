#!/usr/bin/env python3
import argparse
import time
import serial

def send_cmd(ser, cmd):
    ser.write((cmd + "\r\n").encode("ascii"))
    ser.flush()

def drain(ser, duration_s, out_lines, stop_prefix=None):
    end_t = time.time() + duration_s
    buf = b""
    while time.time() < end_t:
        chunk = ser.read(256)
        if chunk:
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                text = line.decode("utf-8", errors="replace").rstrip("\r")
                out_lines.append(text)
                print(text, flush=True)
                if stop_prefix and text.startswith(stop_prefix):
                    return True
    return False

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("scenario", choices=["S1", "S2", "S3"])
    ap.add_argument("--url", default="rfc2217://127.0.0.1:4000")
    ap.add_argument("--duration", type=int, default=15)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()

    ser = serial.serial_for_url(args.url, baudrate=115200, timeout=0.05)
    lines = []

    # Handshake: wake up RFC2217 stream without reset_input_buffer()
    time.sleep(0.5)
    send_cmd(ser, "")
    time.sleep(0.2)
    send_cmd(ser, "STATS RESET")
    if not drain(ser, 2.5, lines, stop_prefix="OK STATS RESET"):
        print("[WARN] No response to STATS RESET — check if Wokwi simulator is running!", flush=True)

    t_end = time.time() + args.duration
    step = 0
    while time.time() < t_end:
        if args.scenario == "S1":
            drain(ser, 1.0, lines)
        elif args.scenario == "S2":
            if step % 4 == 0:
                send_cmd(ser, "STATUS")
            if step % 8 == 0:
                send_cmd(ser, "INC")
            drain(ser, 1.0, lines)
        elif args.scenario == "S3":
            send_cmd(ser, "STATUS")
            send_cmd(ser, "INC")
            if step % 2 == 0:
                send_cmd(ser, "DUMP 20")
            for _ in range(5):
                send_cmd(ser, "STATUS")
            drain(ser, 1.0, lines)
        step += 1

    # Flush trailing output before requesting final STATS and MEM
    drain(ser, 1.0, lines)
    send_cmd(ser, "STATS")
    drain(ser, 4.0, lines, stop_prefix="LOAD ")
    send_cmd(ser, "MEM")
    drain(ser, 2.0, lines, stop_prefix="MEM ")
    ser.close()

    with open(args.out, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")

if __name__ == "__main__":
    main()
