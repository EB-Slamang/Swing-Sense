# Live plot of the IMU stream, also saves everything to a CSV file.
#   pip install pyserial matplotlib
#   python live_plot.py COM5        (use your own port)
# Close the PlatformIO serial monitor first or the port will be busy.

import csv
import sys
import threading
import time
from collections import deque

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import serial
from serial.tools import list_ports

BAUD = 921600
WINDOW = 1500   # 3 seconds at 500 Hz
HEADER = ["t_us", "ax_g", "ay_g", "az_g", "gx_dps", "gy_dps", "gz_dps", "clipped"]


def parse_line(line):
    # returns a list of 8 numbers, or None for comments / broken lines
    if line.startswith("#"):
        return None
    parts = line.strip().split(",")
    if len(parts) != 8:
        return None
    try:
        return [float(p) for p in parts]
    except ValueError:
        return None


def reader(port, buf, writer, stop):
    # grab whatever has arrived in one go, reading byte by byte is too slow
    pending = b""
    while not stop.is_set():
        pending += port.read(port.in_waiting or 1)
        *lines, pending = pending.split(b"\n")
        for raw in lines:
            line = raw.decode("ascii", errors="ignore").strip()
            if line.startswith("#"):
                print(line)
                continue
            row = parse_line(line)
            if row:
                writer.writerow(row)
                buf.append(row)


def main():
    if len(sys.argv) < 2:
        print("Usage: python live_plot.py PORT")
        print("Ports found:", [p.device for p in list_ports.comports()])
        return

    port = serial.Serial(sys.argv[1], BAUD, timeout=1)
    name = time.strftime("swing_%Y%m%d_%H%M%S.csv")
    buf = deque(maxlen=WINDOW)
    stop = threading.Event()

    with open(name, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(HEADER)
        thread = threading.Thread(target=reader, args=(port, buf, writer, stop))
        thread.start()

        fig, (top, bottom) = plt.subplots(2, 1, sharex=True, figsize=(10, 6))
        acc_lines = [top.plot([], [], label=a)[0] for a in ("ax", "ay", "az")]
        gyro_lines = [bottom.plot([], [], label=a)[0] for a in ("gx", "gy", "gz")]
        top.set_ylabel("acceleration (g)")
        top.set_ylim(-17, 17)
        bottom.set_ylabel("rotation (deg/s)")
        bottom.set_ylim(-2100, 2100)
        bottom.set_xlabel("time (s)")
        bottom.set_xlim(-3, 0)
        top.legend(loc="upper left")
        bottom.legend(loc="upper left")

        def update(_):
            rows = list(buf)
            if not rows:
                return
            # the % handles the microsecond counter wrapping around
            t = [-((rows[-1][0] - r[0]) % 2**32) / 1e6 for r in rows]
            for i in range(3):
                acc_lines[i].set_data(t, [r[1 + i] for r in rows])
                gyro_lines[i].set_data(t, [r[4 + i] for r in rows])
            clipped = any(r[7] for r in rows)
            top.set_title("CLIPPING" if clipped else "IMU stream")

        anim = FuncAnimation(fig, update, interval=50, cache_frame_data=False)
        try:
            plt.show()
        finally:
            stop.set()
            thread.join()
            port.close()
            print("Saved", name)


if __name__ == "__main__":
    main()