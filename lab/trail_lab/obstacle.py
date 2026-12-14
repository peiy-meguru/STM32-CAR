"""Scenario tests for the same 10 ms obstacle mission used by the firmware.

Coordinates use +x forward and +y right, so a positive mission side (+1)
passes the obstacle at positive y. Plant values are estimates.
"""
from dataclasses import dataclass
from math import cos, hypot, isfinite, sin, sqrt
from numbers import Real

from .controller import Controller, Tuning
from .sim import Plant, Pose

SCENARIOS = ("clear", "bypass", "blocked", "dropout", "lost", "collision")
PHASES = {"RUN": 1, "OUT": 7, "OFFSET": 8, "PARALLEL": 9, "PASS": 10,
          "IN": 12, "SEEK": 13, "ALIGN": 14}


@dataclass(frozen=True)
class Obstacle:
    x_mm: float = 850
    y_mm: float = 0
    radius_mm: float = 70

    def __post_init__(self):
        dimensions = (self.x_mm, self.y_mm, self.radius_mm)
        if any(isinstance(n, bool) or not isinstance(n, Real) for n in dimensions):
            raise ValueError("obstacle dimensions must be real numbers")
        if (not all(isfinite(n) and abs(n) <= 10000 for n in dimensions)
                or self.radius_mm <= 0):
            raise ValueError("obstacle dimensions must be finite and radius positive")


def _ray_circle(x, y, angle, obstacle, maximum):
    """Return the nearest forward intersection, capped to the sensor range."""
    ox, oy = obstacle.x_mm - x, obstacle.y_mm - y
    if ox * ox + oy * oy <= obstacle.radius_mm ** 2:
        return 1.0  # A sensor embedded in an obstacle reports a near return.
    dx, dy = cos(angle), sin(angle)
    along = ox * dx + oy * dy
    if along <= 0:
        return maximum
    perpendicular = ox * ox + oy * oy - along * along
    inside = obstacle.radius_mm ** 2 - perpendicular
    if inside < 0:
        return maximum
    return min(maximum, max(1.0, along - sqrt(inside)))


def _line_mask(pose, plant, line_end_mm):
    mask = 0
    for bit, (px, py) in enumerate(pose.probes(plant)):
        if 0 <= px <= line_end_mm and abs(py) <= plant.width_mm / 2:
            mask |= 1 << bit
    return mask


def _scene(scenario):
    if scenario == "clear":
        return ()
    if scenario == "collision":
        return (Obstacle(0, 0, 60),)
    if scenario in SCENARIOS:
        return (Obstacle(),)
    raise ValueError(f"unknown obstacle scenario: {scenario}")


def simulate(scenario="bypass", *, obstacles=None, cfg=Tuning(),
             plant=Plant(260, 260, 130, 30, 30, 90, 0), ticks=1600,
             start_y=0.0, max_range=1200, side=1, turn_ms=650, offset_ms=1520):
    """Yield pre-motion samples; ``ticks`` are fixed 10 ms control intervals.

    ``blocked`` models a stuck-near echo during the scan; ``dropout`` removes
    echoes; ``lost`` removes the line only during reacquisition. ``collision``
    starts with a known overlap to exercise the footprint detector.
    """
    if scenario not in SCENARIOS:
        raise ValueError(f"unknown obstacle scenario: {scenario}")
    if type(ticks) is not int or not 1 <= ticks <= 100000:
        raise ValueError("ticks must be an integer in 1..100000")
    if (isinstance(start_y, bool) or not isinstance(start_y, Real)
            or not isfinite(start_y) or abs(start_y) > 10000):
        raise ValueError("start_y must be finite and within 10000 mm")
    if (isinstance(max_range, bool) or not isinstance(max_range, Real)
            or not isfinite(max_range) or not 20 <= max_range <= 4000):
        raise ValueError("max_range must be within the sensor range 20..4000 mm")
    if type(side) is not int or side not in (-1, 1):
        raise ValueError("invalid detour side")
    if not isinstance(cfg, Tuning) or not isinstance(plant, Plant):
        raise ValueError("cfg and plant must use the lab model types")
    try:
        items = tuple(_scene(scenario) if obstacles is None else obstacles)
    except TypeError as error:
        raise ValueError("obstacles must be an iterable of circular obstacles") from error
    if len(items) > 64 or any(not isinstance(item, Obstacle) for item in items):
        raise ValueError("provide at most 64 valid circular obstacles")

    pose = Pose(y=start_y)
    line_end = 720 if scenario == "lost" else float("inf")
    previous_phase = 1
    with Controller(cfg, "avoid", side=side, turn_ms=turn_ms, offset_ms=offset_ms,
                    geometry=plant.line_geometry) as controller:
        for i in range(ticks):
            mask = _line_mask(pose, plant, line_end)
            if scenario == "lost" and previous_phase == PHASES["SEEK"]:
                mask = 0
            distance = min((_ray_circle(pose.x, pose.y, pose.angle, item, max_range)
                            for item in items), default=max_range)
            phase = previous_phase
            forced = scenario == "blocked" and phase == PHASES["OUT"]
            dropout = scenario == "dropout" and i >= 24
            measured = None
            if i % 6 == 0 and not dropout:
                measured = 200 if forced else round(distance)
            output = controller.tick(mask, i == 0, range_mm=measured)
            # Phase values are part of the public C++ enum; tracking the previous
            # output lets fault injection target a real state transition.
            previous_phase = output.phase
            clearance = min((hypot(pose.x-item.x_mm, pose.y-item.y_mm)
                             - item.radius_mm - plant.axle_mm / 2 for item in items),
                            default=None)
            collision = clearance is not None and clearance <= 0
            yield {"ms": i * 10, "x": pose.x, "y": pose.y, "angle": pose.angle,
                   "raw": mask, "range_mm": distance, "clearance_mm": clearance,
                   "collision": collision,
                   **output._asdict()}
            if collision or output.fault or output.phase == 0:
                break
            if pose.x >= 1500 and output.phase == PHASES["RUN"] and mask in (2, 4, 6) and abs(pose.y) <= 15:
                break
            pose.advance(plant, output)


def score(rows, goal_x=1500):
    """Score course completion separately from obstacle-detour completion."""
    if not rows:
        raise ValueError("simulation produced no rows")
    if isinstance(goal_x, bool) or not isinstance(goal_x, Real) or not isfinite(goal_x):
        raise ValueError("goal_x must be a finite distance")
    detour_order = (7, 8, 9, 10, 12, 13, 14, 1)
    cursor = 0
    reacquired = False
    for row in rows:
        phase = row["phase"]
        if cursor < len(detour_order) and phase == detour_order[cursor]:
            cursor += 1
        if (cursor >= len(detour_order) - 1 and phase == 1
                and row["raw"] in (2, 4, 6) and abs(row["y"]) <= 15):
            reacquired = True
    end = rows[-1]
    collision = any(row["collision"] for row in rows)
    clearance = min((row["clearance_mm"] for row in rows
                     if row["clearance_mm"] is not None), default=None)
    reached = end["x"] >= goal_x
    # Obstacle-free courses need no detour; obstacle runs must visit every recovery state.
    complete = clearance is None or cursor == len(detour_order)
    return {"ticks": len(rows), "fault": end["fault"], "phase": end["phase"],
            "collision": collision, "detour": cursor == len(detour_order),
            "reacquired": reacquired, "min_clearance_mm": clearance,
            "progress_mm": end["x"], "reached": reached,
            "success": complete and end["fault"] == 0 and not collision and reached
                       and (clearance is None or reacquired)}
