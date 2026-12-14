#!/usr/bin/env python3
"""Create the 1 MiB fixture and report stable median timings for lab operations."""
import argparse
import json
import os
import platform
import statistics
import subprocess
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "lab"))

from trail_lab import analysis, codec, experiments, sim  # noqa: E402
from trail_lab.controller import Tuning  # noqa: E402

REGION_BYTES = 1 << 20
SLOT_BYTES = 80
HEADER_BYTES = 256


def fixture(recorder):
    """Expand a real host-recorder sample into committed slots in one flash region."""
    with tempfile.TemporaryDirectory(prefix="trail-benchmark-") as folder:
        sample_path = Path(folder) / "sample.bin"
        subprocess.run([str(recorder), str(sample_path)], check=True)
        sample_rows = codec.decode(sample_path.read_bytes())
    if not sample_rows:
        raise RuntimeError("host recorder produced no valid sample rows")

    region = bytearray(b"\xff") * REGION_BYTES
    region[:len(codec.HEADER)] = codec.HEADER
    capacity = (REGION_BYTES - HEADER_BYTES) // SLOT_BYTES
    for index in range(capacity):
        row = sample_rows[index % len(sample_rows)].copy()
        sequence = index + 1
        row.update(commit_sequence=sequence, sequence=sequence,
                   control_cycle=sequence, sensor_sequence=sequence,
                   timestamp_tick_10ms=sequence & 0xffff,
                   sensor_timestamp_tick_10ms=sequence & 0xffff,
                   session_id=(index // 100) & 0xff)
        offset = HEADER_BYTES + index * SLOT_BYTES
        codec.PAYLOAD.pack_into(region, offset, *(row[name] for name in codec.FIELDS))
        region[offset + 76:offset + SLOT_BYTES] = codec.SEAL
    return bytes(region)


def median_ms(operation, repeats):
    operation()  # Warm imports, allocator and shared-library entry points.
    samples = []
    for _ in range(repeats):
        started = time.perf_counter_ns()
        operation()
        samples.append((time.perf_counter_ns() - started) / 1_000_000)
    return round(statistics.median(samples), 3)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--recorder", type=Path, required=True,
                        help="host test/recording executable built from this checkout")
    parser.add_argument("--library", type=Path, required=True,
                        help="host trail_sim shared library built from this checkout")
    parser.add_argument("--repeats", type=int, default=7)
    args = parser.parse_args()
    if not 3 <= args.repeats <= 31:
        parser.error("--repeats must be in 3..31")
    if not args.recorder.is_file() or not args.library.is_file():
        parser.error("recorder and shared library must exist")
    os.environ["TRAIL_SIM_LIBRARY"] = str(args.library.resolve())

    region = fixture(args.recorder.resolve())
    rows = codec.decode(region, "region")
    if len(rows) != (REGION_BYTES - HEADER_BYTES) // SLOT_BYTES:
        raise RuntimeError("benchmark fixture did not fill the expected ELOG capacity")

    results = {
        "decode_1mib_ms": median_ms(lambda: codec.decode(region, "region"), args.repeats),
        "report_13104_rows_ms": median_ms(lambda: analysis.report(rows), args.repeats),
        "six_tracks_600_ticks_ms": median_ms(
            lambda: sim.evaluate(Tuning(), sim.Plant(), trials=1), args.repeats),
        "all_sensor_transitions_ms": median_ms(
            lambda: experiments.check(0, 0), args.repeats),
    }
    print(json.dumps({"python": platform.python_version(), "platform": platform.platform(),
                      "region_bytes": len(region), "rows": len(rows), "repeats": args.repeats,
                      "median": results}, indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
