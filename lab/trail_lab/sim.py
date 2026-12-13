"""Fixed-step differential drive model. Parameters are estimates until calibrated."""
from dataclasses import astuple, dataclass, replace
from math import cos, exp, isfinite, sin, sqrt
from statistics import fmean

from .controller import Controller, Tuning
from .track import centerline, project


@dataclass(frozen=True)
class Plant:
    left_mm_s: float = 800
    right_mm_s: float = 800
    axle_mm: float = 130
    lookahead_mm: float = 60
    width_mm: float = 30
    lag_ms: float = 55
    deadband: float = 80

    def __post_init__(self):
        if not all(isfinite(x) and 0 < x <= 10000 for x in astuple(self)[:-1]):
            raise ValueError("expected finite positive geometry, speed and lag")
        if not 0 <= self.deadband < 1000:
            raise ValueError("invalid motor deadband")

    def velocity(self, pwm, speed, previous, brake):
        command = max(0, abs(pwm) - self.deadband) / (1000 - self.deadband)
        target = (-speed if pwm < 0 else speed) * command
        # Braking shorts the motor terminals, unlike a coasting zero command.
        decay = exp(-10 / (self.lag_ms * (0.25 if brake else 1)))
        return previous * decay + target * (1 - decay)


def calibrate(distance, seconds, pwm, radius, left, right, lookahead, lag=55):
    """Infer effective wheel separation from steady circle motion at known PWM."""
    if not (0 < pwm <= 1000 and 0 <= left <= 1000 and 0 <= right <= 1000
            and left != right and seconds > 0 and distance > 0):
        raise ValueError("use positive measurements and unequal forward circle commands")
    speed = distance / seconds * 1000 / pwm
    axle = 2 * radius * abs(left-right) / (left+right)
    return Plant(speed, speed, axle, lookahead, lag_ms=lag, deadband=0)


def simulate(track="s", cfg=Tuning(), plant=Plant(), mode="follow", ticks=600, seed=0,
             start_mm=0):
    """Yield pre-motion poses and commands for the following 10 ms interval."""
    points = centerline(track, seed)
    x, y, angle = 0.0, start_mm, 0.0
    vl = vr = 0.0
    index = 0
    with Controller(cfg, mode) as controller:
        for i in range(ticks):
            index, distance = project(points, index, x, y)
            c, s = cos(angle), sin(angle)
            mask = 0
            for bit, offset in enumerate((-49, -12, 12, 49)):
                _, lateral = project(points, index + round(plant.lookahead_mm/5),
                                     x + c*plant.lookahead_mm - s*offset,
                                     y + s*plant.lookahead_mm + c*offset)
                if abs(lateral) <= plant.width_mm / 2:
                    mask |= 1 << bit
            out = controller.tick(mask, i == 0)
            yield dict(ms=i*10, x=x, y=y, angle=angle, progress_mm=index*5,
                       lateral_mm=distance, raw=mask, **out._asdict())
            if out.fault or out.phase == 0 or index == len(points)-1:
                break
            vl = plant.velocity(out.left, plant.left_mm_s, vl, out.brake)
            vr = plant.velocity(out.right, plant.right_mm_s, vr, out.brake)
            turn = (vl-vr) * 0.01 / plant.axle_mm
            advance = (vl+vr) * 0.005
            x += advance * cos(angle + turn/2)
            y += advance * sin(angle + turn/2)
            angle += turn


def score(rows):
    rms = sqrt(fmean(r["lateral_mm"]**2 for r in rows))
    blind = fmean(r["raw"] == 0 for r in rows)
    effort = fmean(abs(r["left"]-r["right"]) for r in rows)
    progress = rows[-1]["progress_mm"]
    fault = rows[-1]["fault"]
    # Penalize early stops; otherwise a stationary vehicle can appear perfect.
    cost = rms + 100*blind + 0.01*effort + 1000*bool(fault) - 0.01*progress
    return dict(cost=cost, rms_mm=rms, blind=blind, differential=effort,
                progress_mm=progress, fault=fault)


def evaluate(cfg, plant, trials=1, **kwargs):
    results = [score(list(simulate(track, cfg, plant, seed=i, start_mm=(-1)**i * 8, **kwargs)))
               for i in range(trials) for track in ("straight", "left", "entry_r400", "s", "mixed", "random")]
    return {k: fmean(r[k] for r in results) for k in results[0] if k != "fault"} | {
        "faults": sum(bool(r["fault"]) for r in results), "runs": len(results)}


def sweep(cfg, plant, field, values, **kwargs):
    for value in values:
        yield {field: value, **evaluate(replace(cfg, **{field: value}), plant, **kwargs)}
