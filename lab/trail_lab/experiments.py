"""Command adapters for model calibration and bounded parameter experiments."""
import json
from dataclasses import asdict, replace
from pathlib import Path
from random import Random

from . import codec, obstacle, sim
from .controller import Controller, Tuning
from .track import TRACKS, centerline


def check(random, seed):
    if random < 0:
        raise ValueError("random count must be nonnegative")
    rng = Random(seed)
    cases = [Tuning()] + [Tuning(kp=rng.randrange(8193), ki=rng.randrange(8193),
                                 kd=rng.randrange(1025), peak=rng.randint(300, 1000),
                                 sharp=i % 2, trim=rng.randint(-250, 250)) for i in range(random)]
    for cfg in cases:
        # All ordered transitions, including high derivative jumps across the full array.
        for start in range(16):
            for end in range(16):
                with Controller(cfg) as c:
                    for step, mask in enumerate((start, start, end, end, end)):
                        row = c.tick(mask, step == 0)
                        if row.fault or max(abs(row.left), abs(row.right)) > cfg.peak:
                            raise ValueError(f"unsafe output {cfg}: {start}->{end}")
                    if row.mask != end or not c.tick(end, True).brake:
                        raise ValueError(f"unstable input or missed stop: {start}->{end}")
    return {"transitions": len(cases)*256, "seed": seed}


def write_json(path, result):
    if path:
        with path.open("x", encoding="utf-8") as out:
            json.dump(result, out, indent=2, allow_nan=False)
    return result


def execute(a):
    if a.command == "obstacle":
        plant = sim.Plant(**json.loads(a.plant.read_text(encoding="utf-8"))) if a.plant else sim.Plant(260, 260, 130, 30, 30, 90, 0)
        rows = list(obstacle.simulate(a.scenario, plant=plant, ticks=a.ticks, start_y=a.offset,
                                      side=a.side, turn_ms=a.turn_ms, offset_ms=a.offset_ms))
        if a.output:
            codec.save(a.output, rows)
        return obstacle.score(rows)
    if a.command == "model":
        from .mesh import export
        return export(a.output, a.axle, a.reach)
    if a.command == "encode":
        from .model import encode
        return encode(a.folder, a.output, a.fps)
    if a.command == "params":
        return {"tuning": asdict(Tuning()), "plant": asdict(sim.Plant())}
    if a.command == "check":
        return check(a.random, a.seed)
    if a.command == "calibrate":
        plant = sim.calibrate(a.distance, a.seconds, a.pwm, a.radius, a.left, a.right, a.lookahead, a.lag)
        return write_json(a.output, asdict(plant))
    plant = sim.Plant(**json.loads(a.plant.read_text(encoding="utf-8"))) if a.plant else sim.Plant()
    tuning = Tuning()
    for pair in a.set:
        key, value = pair.split("=", 1)
        if key in asdict(tuning):
            tuning = replace(tuning, **{key: int(value)})
        else:
            plant = replace(plant, **{key: float(value)})
    common = dict(mode=a.mode, ticks=a.ticks)
    if a.command in ("sim", "render"):
        rows = list(sim.simulate(a.track, tuning, plant, seed=a.seed, start_mm=a.offset, **common))
        points = centerline(a.track, a.seed)
        if a.command == "render":
            from .model import render
            render(a.output, points, rows, plant, a.camera, a.fps, a.frames)
        else:
            if a.output:
                codec.save(a.output, rows)
            if a.plot:
                from .plot import plot
                plot(a.plot, points, rows)
        return sim.score(rows)
    common["trials"] = a.trials
    if a.command == "eval":
        return sim.evaluate(tuning, plant, **common)
    if a.command == "sweep":
        values = range(a.start, a.stop + 1, a.step)
        if a.start > a.stop or a.stop - a.start >= 500 * a.step:
            raise ValueError("choose 1..500 sweep points")
        return list(sim.sweep(tuning, plant, a.field, values, **common))
    baseline = sim.evaluate(tuning, plant, **common)
    candidates = []
    for key, step, high in [("kp", 100, 8192), ("ki", 10, 8192), ("kd", 4, 1024), ("trim", 20, 250)]:
        values = [getattr(tuning, key) + sign*step for sign in (-1, 1)]
        values = [v for v in values if (-250 if key == "trim" else 0) <= v <= high]
        for row in sim.sweep(tuning, plant, key, values, **common):
            row["change_in_cost"] = row["cost"] - baseline["cost"]
            candidates.append(row)
    return {"baseline": baseline, "ranked": sorted(candidates, key=lambda r: r["cost"])[:a.top]}

def register(commands, positive):
    def command(name, description):
        p = commands.add_parser(name, help=description, description=description)
        p.set_defaults(action=execute)
        return p

    p = command("obstacle", "simulate a range-aware detour on a straight course")
    p.add_argument("--scenario", choices=obstacle.SCENARIOS, default="bypass")
    p.add_argument("--side", type=int, choices=(-1, 1), default=1, help="+1 right, -1 left")
    p.add_argument("--plant", type=Path, help="board/vehicle calibration JSON")
    p.add_argument("--turn-ms", type=positive, default=650, help="simulated obstacle pivot time")
    p.add_argument("--offset-ms", type=positive, default=1520, help="simulated lateral offset duration")
    p.add_argument("--ticks", type=positive, default=2000)
    p.add_argument("--offset", type=float, default=0, help="initial lateral offset in mm")
    p.add_argument("--output", type=Path)
    p = command("model", "write an OBJ vehicle mesh")
    p.add_argument("output", type=Path)
    p.add_argument("--axle", type=positive, default=130)
    p.add_argument("--reach", type=positive, default=60)
    p = command("encode", "encode numbered PNG frames to MP4")
    p.add_argument("folder", type=Path)
    p.add_argument("output", type=Path)
    p.add_argument("--fps", type=positive, default=25)
    command("params", "print tuning and plant defaults")
    p = command("check", "exercise every ordered input pair")
    p.add_argument("--random", type=int, default=0)
    p.add_argument("--seed", type=int, default=0)
    p = command("calibrate", "estimate effective plant from straight and circle measurements (mm, s, permille)")
    for name in ("distance", "seconds", "pwm", "radius", "left", "right", "lookahead"):
        p.add_argument("--" + name, type=float, required=True)
    p.add_argument("--lag", type=float, default=55)
    p.add_argument("--output", type=Path)
    for name, description in [("sim", "simulate one trajectory"), ("eval", "score a fixed course suite"),
                              ("sweep", "vary a single firmware setting"),
                              ("suggest", "rank nearby settings using the same trials"),
                              ("render", "render a simulation to PNG frames or MP4")]:
        p = command(name, description)
        p.add_argument("--plant", type=Path, help="board/vehicle calibration JSON")
        p.add_argument("--set", action="append", default=[], metavar="KEY=VALUE")
        p.add_argument("--mode", choices=("follow", "repeat", "step"), default="follow")
        p.add_argument("--ticks", type=positive, default=600)
        if name in ("sim", "render"):
            p.add_argument("--track", choices=TRACKS, default="s")
            p.add_argument("--seed", type=int, default=0)
            p.add_argument("--offset", type=float, default=0, help="initial lateral offset (mm)")
            p.add_argument("--output", type=Path, required=name == "render")
        else:
            p.add_argument("--trials", type=positive, default=1)
        if name == "sim":
            p.add_argument("--plot", type=Path, help="write SVG")
        if name == "render":
            p.add_argument("--camera", choices=("chase", "overhead"), default="chase")
            p.add_argument("--fps", type=positive, default=25)
            p.add_argument("--frames", type=positive)
        if name == "sweep":
            p.add_argument("--field", choices=asdict(Tuning()), required=True)
            p.add_argument("--from", dest="start", type=int, required=True)
            p.add_argument("--to", dest="stop", type=int, required=True)
            p.add_argument("--step", type=positive, required=True)
        if name == "suggest":
            p.add_argument("--top", type=positive, default=4)
