"""Binary interchange, including legacy motion and manual-step recordings."""
import csv
import struct
from pathlib import Path

PAYLOAD = struct.Struct("<4I6BHIIhHhhii4h2H6B3H2BH")
FIELDS = """commit_sequence sequence control_cycle sensor_sequence raw_bits black_mask
line_pattern flags format_tag obstacle_state ultrasonic_distance_mm lost_duration_ms
uncertain_duration_ms position_milli confidence_milli error_milli correction_milli
integral_milli derivative_milli_per_s requested_left requested_right applied_left
applied_right left_en_pwm right_en_pwm gpioa_levels gpiod_levels left_state right_state
pwm_tick storage_latency_ms timestamp_tick_10ms sensor_timestamp_tick_10ms
speed_limit_permille speed_stage session_id fault_code""".split()
STEP, MOTION = 0xA4, 0xA5
STEP_ADAPTED, MOTION_ADAPTED = 0xA7, 0xA6
STEP_TAGS = {STEP, STEP_ADAPTED}
MOTION_TAGS = {MOTION, MOTION_ADAPTED}
SEAL = struct.pack("<I", 0xA55AA55A)
HEADER = struct.pack("<IHHI", 0x454C4F47, 1, 80, 1 << 20)


def decode(data, source="flash"):
    """Return committed rows in acquisition order. Keep physical slot numbers."""
    if source == "region":
        if not data.startswith(HEADER) or len(data) != 1 << 20:
            raise ValueError("expected a full ELOG v1 region")
        data = data[256:]
    stride = {"ram": 76, "flash": 80, "region": 80}[source]
    if len(data) % stride:
        raise ValueError("incomplete dump, retain the original and retry")
    rows = []
    for offset in range(0, len(data), stride):
        if stride == 80 and data[offset + 76:offset + 80] != SEAL:
            continue
        r = dict(zip(FIELDS, PAYLOAD.unpack_from(data, offset), strict=True))
        if not r["sequence"] or r["commit_sequence"] not in (r["sequence"], 0 if stride == 80 else -1):
            continue
        r["slot"] = offset // stride
        r.update(run_start=0, step_id=0, step_phase=0, step_ms=0,
                 black_count=r["black_mask"].bit_count(), valid=r["flags"] & 1,
                 detected=int(bool(r["black_mask"])), io_ok=(r["flags"] >> 4) & 1)
        if r["format_tag"] in STEP_TAGS:
            r.update(run_start=r["uncertain_duration_ms"], step_id=r["control_cycle"],
                     step_phase=r["obstacle_state"], step_ms=r["lost_duration_ms"],
                     obstacle_state=0, lost_duration_ms=0, uncertain_duration_ms=0)
        elif r["format_tag"] not in MOTION_TAGS:
            count, valid, detected, ok = data[offset + 20:offset + 24]
            r.update(format_tag=0, obstacle_state=0, ultrasonic_distance_mm=0,
                     black_count=count, valid=valid, detected=detected, io_ok=ok)
        rows.append(r)
    if source == "ram" and rows:
        # Small ring, possibly straddling sequence wrap. Sort relative to one sample.
        anchor = rows[0]["sequence"]
        rows.sort(key=lambda r: (r["sequence"] - anchor + 2**31) % 2**32)
    return rows


def cell(key, value):
    """Earlier CSV exporters used unprefixed hexadecimal tags and text booleans."""
    token = value.strip().lower()
    if token in ("true", "false"):
        return int(token == "true")
    if key == "format_tag" and token in ("a4", "a5", "a6", "a7", "step", "motion"):
        return {"a4": STEP, "step": STEP, "a5": MOTION, "motion": MOTION,
                "a6": MOTION_ADAPTED, "a7": STEP_ADAPTED}[token]
    try:
        return int(token, 16 if token.startswith("0x") else 10)
    except ValueError:
        return value


def load(path, source="flash"):
    path = Path(path)
    if path.suffix.lower() != ".csv":
        return decode(path.read_bytes(), source)
    with path.open(encoding="utf-8-sig", newline="") as stream:
        rows = []
        for raw in csv.DictReader(stream):
            if None in raw:
                raise ValueError("CSV row is wider than its header")
            row = {k.lower(): cell(k.lower(), v) for k, v in raw.items() if v}
            if row.get("format_tag") in STEP_TAGS:
                for key, alias in (("step_id", "control_cycle"), ("run_start", "uncertain_duration_ms"),
                                   ("step_ms", "lost_duration_ms"), ("step_phase", "obstacle_state")):
                    if key not in row and alias in row:
                        row[key] = row[alias]
                row["obstacle_state"] = 0
            rows.append(row)
        return rows


def save(path, rows):
    if not rows:
        raise ValueError("no matching records")
    with Path(path).open("x", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(dict.fromkeys(k for row in rows for k in row)))
        writer.writeheader()
        writer.writerows(rows)
