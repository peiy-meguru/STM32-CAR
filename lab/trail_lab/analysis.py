"""Segment before filtering: never join turns across boots or missing samples."""
from collections import Counter
from itertools import groupby
from math import sqrt
from statistics import fmean

from .codec import MOTION_ADAPTED, MOTION_TAGS, STEP_ADAPTED, STEP_TAGS


def identity(r):
    return (r.get("format_tag", 0), r["session_id"], r.get("run_start", 0), r["speed_stage"])


def runs(rows):
    return [list(items) for _, items in groupby(rows, identity)]


def interval(a, b):
    return (b["timestamp_tick_10ms"] - a["timestamp_tick_10ms"]) % 65536


def spacing(a, b, stride):
    # A continuous recording always publishes its final idle frame, even off cadence.
    ticks = interval(a, b)
    if a.get("format_tag") in STEP_TAGS:
        return 1
    if b.get("obstacle_state") == 0 and b.get("format_tag") and 0 < ticks < stride:
        return ticks
    return stride


def gap(a, b, stride):
    # Sequence zero is reserved for an uncommitted SRAM row.
    delta = (b["sequence"] - a["sequence"]) % 0xFFFFFFFF
    return delta != spacing(a, b, stride)


def consistent_drive(row):
    """Check the applied command against direction pins and both duty settings.

    EN levels are instantaneous samples of a PWM waveform, not the duty cycle.
    Older stop rows can set the brake flag after both channels are disabled.
    """
    left, right = row["applied_left"], row["applied_right"]
    pins = (row["gpioa_levels"] & 7) | ((row["gpiod_levels"] & 1) << 3)
    expected = (8 if left > 0 else 4 if left < 0 else 0) | (1 if right > 0 else 2 if right < 0 else 0)
    duty = row["left_en_pwm"], row["right_en_pwm"]
    tag = row.get("format_tag")
    if tag in (MOTION_ADAPTED, STEP_ADAPTED):
        # Revised tags store the board adapter's post-calibration bridge pairs.
        expected = (row["right_state"] & 3) | ((row["left_state"] & 3) << 2)
        if pins != expected or max(duty) > 1000:
            return False
        return duty == (1000, 1000) if row["flags"] & 2 else True
    if row["flags"] & 2:
        return pins == left == right == 0 and duty in ((0, 0), (1000, 1000))
    return pins == expected and duty == (abs(left), abs(right)) and max(duty) <= 1000


def rejection(row):
    """First exclusion reason. Keep this order stable for reproducible reports."""
    flags = row["flags"]
    if row["fault_code"]:
        return "fault"
    if flags & 0x62:
        return "stopped_or_inhibited"
    if flags & 17 != 17 or row["timestamp_tick_10ms"] != row["sensor_timestamp_tick_10ms"]:
        return "sensor"
    if not consistent_drive(row):
        return "drive"
    if row.get("format_tag") in STEP_TAGS:
        if row.get("step_phase") != 1:
            return "outside_step"
    elif row.get("obstacle_state", 0) not in (0, 1):
        return "manoeuvre"
    if flags & 4 or row["black_mask"] in (0, 9, 15) or row["confidence_milli"] <= 0:
        return "no_position"
    if flags & 8:
        return "clipped"
    if max(abs(row["applied_left"]), abs(row["applied_right"])) < 300:
        return "low_drive"
    return None


def usable(row):
    return rejection(row) is None


def turn_summary(rows):
    """Statistics for a single contiguous window; include bridged neutral samples."""
    errors = [r["error_milli"] for r in rows]
    return dict(first=rows[0]["sequence"], last=rows[-1]["sequence"], samples=len(rows),
                masks=dict(Counter(r["black_mask"] for r in rows)),
                error_range=[min(errors), max(errors)],
                mean_steering=fmean(r["correction_milli"] for r in rows),
                mean_left=fmean(r["applied_left"] for r in rows),
                mean_right=fmean(r["applied_right"] for r in rows),
                mean_difference=fmean(r["applied_left"] - r["applied_right"] for r in rows))


def windows(rows, direction, bridge=2, minimum=2, stride=1):
    """Keep short ambiguous gaps inside a turn; exclude trailing neutral frames."""
    wanted = {"left": -1, "right": 1}[direction]
    for run in runs(rows):
        current, pending, hits, prev = [], [], 0, None
        for r in run + [None]:
            if r is None or r["fault_code"] or r["flags"] & 0x62 or not r["flags"] & 1:
                sign = -wanted
            elif r["black_mask"] in (0, 6, 9, 15):
                sign = 0
            else:
                # The sign of historical STEP error differs from motion error.
                # Geometry, unlike the controller convention, is common to both.
                position = sum(mm for i, mm in enumerate((-49, -12, 12, 49))
                               if r["black_mask"] & (1 << i))
                sign = (position > 0) - (position < 0)
            split = prev and r and (gap(prev, r, stride) or interval(prev, r) != spacing(prev, r, stride)
                                    or prev.get("step_id") != r.get("step_id"))
            if split or sign == -wanted or (not sign and len(pending) >= bridge):
                if hits >= minimum:
                    yield current
                current, pending, hits = [], [], 0
            if sign == wanted:
                current.extend(pending)
                current.append(r)
                pending = []
                hits += 1
            elif current and not sign:
                pending.append(r)
            prev = r


def metrics(rows, stride=1):
    errors = [r["error_milli"] for r in rows]
    pairs = list(zip(rows, rows[1:]))
    continuous = [(a, b) for a, b in pairs if a.get("step_id") == b.get("step_id")]
    n = len(rows)
    steps = []
    if rows[0].get("format_tag") in STEP_TAGS:
        for _, group in groupby(rows, lambda r: r["step_id"]):
            step = list(group)
            # Some recordings include a stationary sample in the first drive slot.
            phases = [r["step_phase"] for r in step]
            complete = (phases[0] in (0, 1) and phases[1:] == [1]*11 + [2]*12 + [3]
                        and [r["step_ms"] for r in step] == list(range(0, 241, 10)))
            steps.append(complete)
    end = rows[-1]
    stopped = not any(end[k] for k in ("applied_left", "applied_right", "left_en_pwm", "right_en_pwm"))
    reasons = Counter(map(rejection, rows))
    accepted = reasons.pop(None, 0)
    return dict(run=identity(rows[0]), samples=n, usable=accepted, excluded=dict(reasons),
                sequence_gaps=sum(gap(a, b, stride) for a, b in pairs),
                irregular=sum(interval(a, b) != spacing(a, b, stride) for a, b in continuous),
                stale=sum(r["timestamp_tick_10ms"] != r["sensor_timestamp_tick_10ms"] for r in rows),
                invalid=sum((r["flags"] & 17) != 17 for r in rows),
                drive_mismatch=sum(not consistent_drive(r) for r in rows),
                stopped=stopped, steps=len(steps), incomplete_steps=steps.count(False),
                faults=sum(bool(r["fault_code"]) for r in rows),
                lost=sum(bool(r["flags"] & 4) for r in rows),
                clipped=sum(bool(r["flags"] & 8) for r in rows) / n,
                max_io_ms=max(r["storage_latency_ms"] for r in rows),
                mae=fmean(map(abs, errors)), rms=sqrt(fmean(x*x for x in errors)),
                peak=max(map(abs, errors)),
                reversals=sum(a*b < 0 for a, b in zip(errors, errors[1:])))


def report(rows, stride=1):
    summaries = [metrics(run, stride) for run in runs(rows)]
    clean = [s for s in summaries if not any(s[k] for k in
             ("sequence_gaps", "irregular", "stale", "invalid", "faults", "lost", "drive_mismatch"))
             and s["stopped"]
             and s["max_io_ms"] < 10 and s["clipped"] < 0.2 and s["samples"] >= 100
             and s["usable"] >= s["samples"] / 2]
    recent = summaries[-3:]
    review = (len(recent) == 3 and all(s in clean for s in recent)
              and all(s["run"][0] in MOTION_TAGS for s in recent)
              and len({s["run"][1] for s in recent}) == 3
              and len({s["run"][3] for s in recent}) == 1)
    return {"runs": summaries, "ready_for_manual_review": review}


def fit(rows):
    """Estimate Q10 feedback gains, with an intercept for a constant trim.

    Normalize columns before solving the small normal equations. Reject sessions
    with no independent excitation instead of reporting arbitrary gains.
    """
    data = [r for r in rows if usable(r)]
    if len(data) < 8 or len(runs(rows)) != 1:
        raise ValueError("select at least eight usable records from one session and stage")
    inputs = [(r["error_milli"], r["integral_milli"], r["derivative_milli_per_s"], 1) for r in data]
    scale = [max(map(abs, column)) or 1 for column in zip(*inputs)]
    x = [[v / s for v, s in zip(row, scale)] for row in inputs]
    y = [r["correction_milli"] for r in data]
    columns = list(zip(*x))
    matrix = [[sum(a*b for a, b in zip(col, other)) for other in columns + [y]] for col in columns]
    for i in range(4):
        pivot = max(range(i, 4), key=lambda j: abs(matrix[j][i]))
        if abs(matrix[pivot][i]) < 1e-8:
            raise ValueError("insufficient independent input variation")
        matrix[i], matrix[pivot] = matrix[pivot], matrix[i]
        matrix[i] = [v / matrix[i][i] for v in matrix[i]]
        for j in range(4):
            if j != i:
                matrix[j] = [a - matrix[j][i]*b for a, b in zip(matrix[j], matrix[i])]
    gains = [row[-1] / s for row, s in zip(matrix, scale)]
    residual = [v - sum(a*b for a, b in zip(gains, row)) for v, row in zip(y, inputs)]
    return dict(samples=len(data), q10=[g*1024 for g in gains[:3]], bias=gains[3],
                rmse=sqrt(fmean(e*e for e in residual)))
