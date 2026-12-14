"""Fixed-step differential drive model. Parameters are estimates until calibrated."""
from dataclasses import dataclass, replace
from math import cos, exp, isfinite, sin, sqrt
from numbers import Real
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
    right_gain_permille: int = 1000
    left_gain_permille: int = 1000
    range_freshness_ms: int = 300
    probe_offsets_mm: tuple = (-49, -12, 12, 49)

    def __post_init__(self):
        values = (self.left_mm_s, self.right_mm_s, self.axle_mm, self.lookahead_mm,
                  self.width_mm, self.lag_ms)
        if any(isinstance(x, bool) or not isinstance(x, Real) for x in values + (self.deadband,)):
            raise ValueError("plant parameters must be real numbers")
        if not all(isfinite(x) and 0 < x <= 10000 for x in values):
            raise ValueError("expected finite positive geometry, speed and lag")
        if not isfinite(self.deadband) or not 0 <= self.deadband < 1000:
            raise ValueError("invalid motor deadband")
        for gain in (self.right_gain_permille, self.left_gain_permille):
            if type(gain) is not int or not 100 <= gain <= 2000:
                raise ValueError("wheel gains must be integer permille in 100..2000")
        if type(self.range_freshness_ms) is not int or not 1 <= self.range_freshness_ms <= 60000:
            raise ValueError("range freshness must be an integer in 1..60000 ms")
        try:
            offsets = tuple(self.probe_offsets_mm)
        except TypeError as error:
            raise ValueError("probe offsets must contain four ordered millimetre positions") from error
        if (len(offsets) != 4 or any(isinstance(x, bool) or not isinstance(x, Real) for x in offsets)
                or not all(isfinite(x) and abs(x) <= 1000 for x in offsets)
                or any(a >= b for a, b in zip(offsets, offsets[1:]))
                or offsets[0] >= 0 or offsets[-1] <= 0):
            raise ValueError("probe offsets must span left and right in increasing order")
        object.__setattr__(self, "probe_offsets_mm", offsets)

    @property
    def line_geometry(self):
        low, high = self.probe_offsets_mm[0], self.probe_offsets_mm[-1]
        return tuple(round((point - low) * 2000 / (high - low) - 1000)
                     for point in self.probe_offsets_mm)

    def velocity(self, pwm, speed, previous, brake, gain):
        physical_pwm = min(1000, abs(pwm) * gain / 1000)
        command = max(0, physical_pwm - self.deadband) / (1000 - self.deadband)
        target = (-speed if pwm < 0 else speed) * command
        # Braking shorts the motor terminals, unlike a coasting zero command.
        decay = exp(-10 / (self.lag_ms * (0.25 if brake else 1)))
        return previous * decay + target * (1 - decay)


@dataclass
class Pose:
    x: float = 0
    y: float = 0
    angle: float = 0
    vl: float = 0
    vr: float = 0

    def probes(self, plant):
        c, s = cos(self.angle), sin(self.angle)
        for offset in plant.probe_offsets_mm:
            yield (self.x + c * plant.lookahead_mm - s * offset,
                   self.y + s * plant.lookahead_mm + c * offset)

    def advance(self, plant, out):
        # Integrate one 10 ms interval at the midpoint heading, including motor lag.
        self.vl = plant.velocity(out.left, plant.left_mm_s, self.vl, out.brake,
                                 plant.left_gain_permille)
        self.vr = plant.velocity(out.right, plant.right_mm_s, self.vr, out.brake,
                                 plant.right_gain_permille)
        turn = (self.vl - self.vr) * 0.01 / plant.axle_mm
        advance = (self.vl+self.vr) * 0.005
        self.x += advance * cos(self.angle + turn/2)
        self.y += advance * sin(self.angle + turn/2)
        self.angle += turn


def calibrate(distance, seconds, pwm, radius, left, right, lookahead, lag=55):
    """Infer effective wheel separation from steady circle motion at known PWM."""
    values = (distance, seconds, pwm, radius, left, right, lookahead, lag)
    if any(isinstance(x, bool) or not isinstance(x, Real) or not isfinite(x) for x in values):
        raise ValueError("calibration values must be finite real numbers")
    if not (0 < pwm <= 1000 and 0 <= left <= 1000 and 0 <= right <= 1000
            and left != right and seconds > 0 and distance > 0 and radius > 0
            and lookahead > 0 and lag > 0):
        raise ValueError("use positive measurements and unequal forward circle commands")
    speed = distance / seconds * 1000 / pwm
    axle = 2 * radius * abs(left-right) / (left+right)
    return Plant(speed, speed, axle, lookahead, lag_ms=lag, deadband=0)


def simulate(track="s", cfg=Tuning(), plant=Plant(), mode="follow", ticks=600, seed=0,
             start_mm=0):
    """Yield pre-motion poses and commands for the following 10 ms interval."""
    points = centerline(track, seed)
    if (type(ticks) is not int or not 1 <= ticks <= 100000
            or isinstance(start_mm, bool) or not isinstance(start_mm, Real)
            or not isfinite(start_mm) or abs(start_mm) > 10000):
        raise ValueError("ticks must be 1..100000 and lateral offset within 10000 mm")
    if not isinstance(plant, Plant) or not isinstance(cfg, Tuning):
        raise ValueError("cfg and plant must use the lab model types")
    pose = Pose(y=start_mm)
    index = 0
    with Controller(cfg, mode, geometry=plant.line_geometry,
                    range_freshness_ms=plant.range_freshness_ms) as controller:
        for i in range(ticks):
            index, distance = project(points, index, pose.x, pose.y)
            mask = 0
            for bit, (px, py) in enumerate(pose.probes(plant)):
                _, lateral = project(points, index + round(plant.lookahead_mm/5), px, py)
                if abs(lateral) <= plant.width_mm / 2:
                    mask |= 1 << bit
            out = controller.tick(mask, i == 0)
            yield dict(ms=i*10, x=pose.x, y=pose.y, angle=pose.angle, progress_mm=index*5,
                       lateral_mm=distance, raw=mask, **out._asdict())
            if out.fault or out.phase == 0 or index == len(points)-1:
                break
            pose.advance(plant, out)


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
    if type(trials) is not int or not 1 <= trials <= 1000:
        raise ValueError("trials must be an integer in 1..1000")
    results = [score(list(simulate(track, cfg, plant, seed=i, start_mm=(-1)**i * 8, **kwargs)))
               for i in range(trials) for track in ("straight", "left", "entry_r400", "s", "mixed", "random")]
    return {k: fmean(r[k] for r in results) for k in results[0] if k != "fault"} | {
        "faults": sum(bool(r["fault"]) for r in results), "runs": len(results)}


def sweep(cfg, plant, field, values, **kwargs):
    for value in values:
        yield {field: value, **evaluate(replace(cfg, **{field: value}), plant, **kwargs)}
