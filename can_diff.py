#!/usr/bin/env python3
"""
Analyze ESP32 CAN logs using MARK_START / MARK_END windows.

Compares frames captured inside each MARK_START -> MARK_END window against
the baseline frames outside marks, highlighting event-only IDs and specific
bytes that changed during the marked action.

Usage:  python can_diff.py canlog_20261223_091500.txt
        python can_diff.py canlog_20261223_091500.txt --mark 2
"""
import re
import sys
import argparse
from collections import defaultdict

FRAME_RE = re.compile(
    r"^\s*(\d+\.\d+)\s+(L?[0-9A-Fa-f]{2,3})\s+(\d+)\s+((?:[0-9A-Fa-f]{2}\s*)+)$"
)

MARK_RE = re.compile(r"^\s*(\d+\.\d+)\s+(MARK_START|MARK_END)\s+(\d+)")


def parse_log(path):
    baseline_bytes = defaultdict(lambda: [set() for _ in range(8)])
    baseline_counts = defaultdict(int)

    windows = {}
    active_mark = None

    with open(path, "r", encoding="utf-8", errors="replace") as f:
        for line in f:
            m_mark = MARK_RE.match(line)
            if m_mark:
                ts = float(m_mark.group(1))
                kind = m_mark.group(2)
                num = int(m_mark.group(3))
                if kind == "MARK_START":
                    active_mark = num
                    windows[num] = {
                        "start": ts,
                        "end": None,
                        "frames": [],
                        "bytes": defaultdict(lambda: [set() for _ in range(8)]),
                        "counts": defaultdict(int),
                    }
                elif kind == "MARK_END" and active_mark == num:
                    windows[num]["end"] = ts
                    active_mark = None
                continue

            m_frame = FRAME_RE.match(line)
            if not m_frame:
                continue

            ts = float(m_frame.group(1))
            can_id = m_frame.group(2).upper()
            dlc = int(m_frame.group(3))
            data = [int(b, 16) for b in m_frame.group(4).split()]

            if active_mark is not None:
                win = windows[active_mark]
                win["frames"].append((ts, can_id, dlc, data))
                win["counts"][can_id] += 1
                for i, val in enumerate(data):
                    win["bytes"][can_id][i].add(val)
            else:
                baseline_counts[can_id] += 1
                for i, val in enumerate(data):
                    baseline_bytes[can_id][i].add(val)

    return baseline_counts, baseline_bytes, windows


def format_diff_bytes(data, changed_indices):
    out = []
    for i, b in enumerate(data):
        if i in changed_indices:
            out.append(f"[{b:02X}]")
        else:
            out.append(f" {b:02X} ")
    return " ".join(out)


def analyze_window(num, win, base_counts, base_bytes):
    duration = (win["end"] - win["start"]) if win["end"] is not None else 0.0
    print("=" * 78)
    print(f"MARK #{num}  |  Start: {win['start']:.3f}s  End: {win['end'] or 0:.3f}s  "
          f"Duration: {duration:.3f}s  |  Total Frames: {len(win['frames'])}")
    print("=" * 78)

    if not win["frames"]:
        print("  (No CAN frames captured inside this mark window.)\n")
        return

    interesting = {}  # can_id -> (reason, changed_byte_indices)

    for can_id, count in sorted(win["counts"].items()):
        # Case 1: Frame ID never appeared outside of mark windows (event-driven!)
        if base_counts[can_id] == 0:
            interesting[can_id] = ("EVENT-ONLY ID (0 baseline frames)", set(range(8)))
            continue

        # Case 2: Bytes that were static in baseline, or took new values during mark
        new_val_bytes = set()
        static_broken_bytes = set()

        for i in range(8):
            b_set = base_bytes[can_id][i]
            w_set = win["bytes"][can_id][i]
            if not w_set:
                continue
            # Byte was completely constant outside mark, but changed inside mark
            if len(b_set) == 1 and w_set != b_set:
                static_broken_bytes.add(i)
            # Byte took on previously unseen values during mark (filters out rolling counters)
            elif len(b_set) < 16 and not w_set.issubset(b_set):
                new_val_bytes.add(i)

        if static_broken_bytes:
            interesting[can_id] = (
                f"STATIC BASELINE BYTE(S) CHANGED: {sorted(static_broken_bytes)}",
                static_broken_bytes | new_val_bytes,
            )
        elif new_val_bytes:
            interesting[can_id] = (
                f"NEW BYTE VALUE(S) SEEN: {sorted(new_val_bytes)}",
                new_val_bytes,
            )

    if not interesting:
        print("  No unique byte changes isolated vs. baseline. All IDs seen in window:")
        for cid, cnt in sorted(win["counts"].items()):
            print(f"    0x{cid}: {cnt} frames")
        print()
        return

    for can_id, (reason, changed_idx) in interesting.items():
        print(f"\n  ID 0x{can_id}  ({win['counts'][can_id]} frames) -> {reason}")
        # Show baseline sample if available
        if base_counts[can_id] > 0:
            base_preview = []
            for i in range(8):
                vals = sorted(base_bytes[can_id][i])
                if not vals:
                    continue
                if len(vals) == 1:
                    base_preview.append(f" {vals[0]:02X} ")
                else:
                    base_preview.append(f"({len(vals)}v)")
            print(f"    Baseline : {' '.join(base_preview)}")

        # Print unique payload transitions inside the mark window (up to 12 lines)
        seen_payloads = []
        for ts, cid, dlc, data in win["frames"]:
            if cid != can_id:
                continue
            tup = tuple(data)
            if not seen_payloads or seen_payloads[-1][1] != tup:
                seen_payloads.append((ts, tup))

        for ts, tup in seen_payloads[:12]:
            rel_ms = (ts - win["start"]) * 1000.0
            print(f"    +{rel_ms:6.0f}ms : {format_diff_bytes(tup, changed_idx)}")
        if len(seen_payloads) > 12:
            print(f"    ... ({len(seen_payloads) - 12} more state changes)")
    print()


def main():
    ap = argparse.ArgumentParser(description="Isolate CAN signals inside MARK_START/MARK_END windows.")
    ap.add_argument("logfile", help="Path to canlog_*.txt file")
    ap.add_argument("--mark", type=int, default=None, help="Analyze only a specific MARK number")
    args = ap.parse_args()

    base_counts, base_bytes, windows = parse_log(args.logfile)

    if not windows:
        sys.exit("No MARK_START / MARK_END windows found in log file.")

    print(f"Loaded {sum(base_counts.values())} baseline frames across {len(base_counts)} CAN IDs, "
          f"and {len(windows)} mark window(s).\n")

    for num in sorted(windows.keys()):
        if args.mark is not None and num != args.mark:
            continue
        analyze_window(num, windows[num], base_counts, base_bytes)


if __name__ == "__main__":
    main()
