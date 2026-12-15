"""Run with pyserial and the UART bench sketch on three backed-up boards."""
import argparse
import csv
import math
import queue
import secrets
import threading
import time
from pathlib import Path

import serial


class Board:
    def __init__(self, path):
        self.port = serial.Serial(baudrate=115200, timeout=0.25)
        self.port.dtr = False
        self.port.rts = False
        self.port.port = path
        self.port.open()
        self.lines = queue.Queue()
        threading.Thread(target=self.read, daemon=True).start()

    def read(self):
        while self.port.is_open:
            line = self.port.readline().decode(errors="replace").strip()
            if line:
                self.lines.put(line)

    def until(self, prefix, timeout):
        end = time.monotonic() + timeout
        seen = []
        while time.monotonic() < end:
            try:
                line = self.lines.get(timeout=max(0.01, end - time.monotonic()))
            except queue.Empty:
                break
            if line == "ERR" or "panic'ed" in line or "SLEEP_ERROR" in line:
                raise RuntimeError(line)
            if line == prefix or line.startswith(prefix + ","):
                return seen, line
            seen.append(line)
        raise TimeoutError(f"{self.port.port} waiting for {prefix}: {seen[-4:]}")

    def command(self, cmd):
        self.port.write((cmd + "\n").encode())
        return self.until("OK", 5)[0]

    def stats(self):
        line = next(s for s in self.command("stats") if s.startswith("STATS,"))
        return [int(n) for n in line.split(",")[1:]]


def pair(hub, device):
    code = f"{secrets.randbelow(1000000):06d}"
    hub.command("open")
    device.command("join " + code)
    hub.until("CANDIDATE", 55)
    hub.command("approve " + code)
    device.until("ENROLLED", 15)


def profile(label, boards, output):
    hub, sensor, repeater = boards
    before = [b.stats() for b in boards]
    sensor.command("run 1000")
    rows = []
    with (output / (label + ".csv")).open("x", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["index", "status", "elapsed_ms"])
        for index in range(1, 1001):
            _, row = sensor.until("ROW", 5)
            _, status, latency = row.split(",")
            rows.append((int(status), int(latency)))
            writer.writerow([index, status, latency])
        sensor.until("DONE", 5)
    after = [b.stats() for b in boards]
    delta = [[v - u for u, v in zip(a, b)] for a, b in zip(before, after)]
    ok = sorted(t for status, t in rows if status == 2)
    print(label, "recognized", len(ok), "of 1000", "p50/p95/p99",
          [ok[math.ceil(len(ok)*q)-1] for q in (0.50, 0.95, 0.99)] if ok else [],
          "delivered/tx per hub,sensor,repeater", delta, flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("hub", "sensor", "repeater", "output"):
        parser.add_argument(name)
    args = parser.parse_args()
    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=True)
    boards = [Board(path) for path in (args.hub, args.sensor, args.repeater)]
    hub, sensor, repeater = boards
    time.sleep(2)
    for board, role in zip(boards, ("hub", "sensor", "repeater")):
        board.command(role)
    print("Commissioning fake sensor", flush=True)
    pair(hub, sensor)
    profile("direct", boards, output)
    # Reconstruct the terminal to exercise a cold boot's first reservation.
    sensor.command("sensor")
    sensor.command("sleep-run")
    wakes, _ = sensor.until("SLEEP_DONE", 120)
    wakes = [line for line in wakes if line.startswith("WAKE,")]
    print("deep sleep", wakes, flush=True)
    (output / "sleep.csv").write_text("remaining,sequence,checked,journal_commits,status\n" +
                                      "\n".join(line[5:] for line in wakes) + "\n")
    assert len(wakes) == 14
    measurements = [[int(field) for field in row.split(",")[1:]] for row in wakes]
    first_sequence = measurements[0][1]
    assert [row[1] for row in measurements] == list(range(first_sequence, first_sequence + 14))
    assert all(row[3] == 0 for row in measurements[1:])
    checked_at = [i for i, row in enumerate(measurements) if row[2]]
    assert len(checked_at) == 2 and checked_at[0] == 0 and 10 <= checked_at[1] <= 12
    assert all(measurements[i][4] == 2 for i in checked_at)
    print("Commissioning repeater", flush=True)
    pair(hub, repeater)
    sensor.command("via")
    hub.command("via")
    profile("one-repeater", boards, output)
    hub.command("advance")
    sensor.command("probe")
    time.sleep(1.3)
    assert "GEN,1,0" in sensor.command("generation")
    print("Confirmed a calendar rotation via repeater.", flush=True)
    hub.command("direct")
    hub.command("reset")
    repeater.command("probe")
    time.sleep(0.7)
    assert "STATE,2" in repeater.command("state")
    hub.command("via")
    sensor.command("probe")
    time.sleep(0.7)
    assert "STATE,3" in sensor.command("state")
    print("Post-reset repeater recognized; remote terminal received signed absence.", flush=True)


if __name__ == "__main__":
    main()
