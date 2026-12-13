"""Inspect recordings or run reproducible host experiments."""
import argparse
import json
import subprocess
from pathlib import Path

from . import analysis, codec


def recording(args):
    rows = codec.load(args.input, args.source)
    if args.session is not None:
        rows = [r for r in rows if r["session_id"] == args.session]
    if args.stage is not None:
        rows = [r for r in rows if r["speed_stage"] == args.stage]
    if not rows:
        raise ValueError("no matching samples")
    if args.latest:
        rows = analysis.runs(rows)[-1]
    if args.command == "report":
        return analysis.report(rows, args.stride)
    if args.command == "fit":
        return analysis.fit(rows)
    if args.command == "filter":
        rows = list(filter(analysis.usable, rows))
    elif args.command == "turns":
        turns = list(analysis.windows(rows, args.direction, args.bridge, args.minimum, args.stride))
        rows = [dict(r, turn_id=i) for i, turn in enumerate(turns, 1) for r in turn]
    codec.save(args.output, rows)
    result = {"samples": len(rows)}
    if args.command == "turns":
        result["windows"] = [analysis.turn_summary(turn) for turn in turns]
    return result


def positive(value):
    n = int(value)
    if n < 1:
        raise argparse.ArgumentTypeError("expected a positive integer")
    return n


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    for name, help_text in [("decode", "write committed frames to CSV"),
                            ("report", "check timing, continuity and errors"),
                            ("filter", "select moving samples for identification"),
                            ("turns", "write turn windows to CSV"),
                            ("fit", "estimate recorded Q10 gains")]:
        p = commands.add_parser(name, help=help_text)
        p.set_defaults(action=recording)
        p.add_argument("input", type=Path)
        p.add_argument("--source", choices=("ram", "region", "flash"), default="flash")
        p.add_argument("--latest", action="store_true", help="only last contiguous run")
        p.add_argument("--session", type=int)
        p.add_argument("--stage", type=int, choices=(0, 1, 2))
        if name in ("report", "turns"):
            p.add_argument("--stride", type=positive, default=1, help="ticks between motion rows")
        if name in ("decode", "turns", "filter"):
            p.add_argument("output", type=Path)
        if name == "turns":
            p.add_argument("--direction", choices=("left", "right"), required=True)
            p.add_argument("--bridge", type=int, choices=range(11), default=2)
            p.add_argument("--minimum", type=positive, default=2)
    from . import experiments
    experiments.register(commands, positive)
    args = parser.parse_args(argv)
    try:
        print(json.dumps(args.action(args), indent=2, allow_nan=False))
    except (ValueError, KeyError, OSError, TypeError, ImportError, subprocess.CalledProcessError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
