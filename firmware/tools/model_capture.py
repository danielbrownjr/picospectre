#!/usr/bin/env python3
"""Deterministic queue model. Constants are assumptions, not card timings."""
from collections import deque

RATE = 11520  # UART payload bytes/s, 115200 8N1.
STEP_US = 50
DURATION_US = 4_000_000
SECTOR_US = 6500  # Three SPI transfers, programming, scheduling and CPU.
FLUSH_US = 100_000
QUEUE_LIMIT = 256


def arrivals(case):
    rate = 100 if case == "sparse" else RATE
    for i in range(DURATION_US * rate // 1_000_000):
        t = i * 1_000_000 // rate
        if case != "burst" or (t // 100_000) % 2 == 0:
            yield t


def model(case, compact):
    queue = deque()
    stream = iter(arrivals(case))
    incoming = next(stream, None)
    previous = first = busy_until = 0
    used = staged = stored = dropped = sectors = peak = arrived = 0
    for now in range(0, DURATION_US + 1_000_000, STEP_US):
        while incoming is not None and incoming <= now:
            if len(queue) < QUEUE_LIMIT:
                queue.append(incoming)
                peak = max(peak, len(queue))
            else:
                dropped += 1
            arrived += 1
            incoming = next(stream, None)
        if now < busy_until:
            continue
        full = False
        while queue:
            stamp = queue[0]
            length = (11 if staged and stamp - previous >= 65535 else 3) if compact else 12
            if used + length > (468 if compact else 480):
                full = True
                break
            queue.popleft()
            if not staged:
                first = now
            used += length
            staged += 1
            previous = stamp
        if staged and (full or used == (468 if compact else 480) or
                       now - first >= FLUSH_US or now >= DURATION_US):
            busy_until = now + SECTOR_US
            if case == "stall" and now // 100_000 != busy_until // 100_000:
                busy_until += 30_000
            stored += staged
            sectors += 1
            staged = used = 0
    assert arrived == stored + dropped + len(queue) + staged
    return arrived, stored, dropped, len(queue) + staged, sectors, peak


if __name__ == "__main__":
    print("case format arrived stored dropped pending sectors queue_peak")
    for scenario in ("line-rate", "sparse", "burst", "stall"):
        for name, packed in (("legacy", False), ("compact", True)):
            print(scenario, name, *model(scenario, packed))
    for name, records, sectors in (("legacy", 40, 4096), ("compact-same", 156, 4096),
                                   ("compact-max", 156, 65536)):
        print(f"{name}: dense ideal {records * sectors / RATE:.2f}s")
    assert model("line-rate", True)[2:4] == (0, 0)
    assert model("line-rate", False)[2] > 0
    assert model("stall", True)[2] > 0
