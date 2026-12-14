"""Typed, single-owner binding to the host build of the embedded controller."""
import ctypes as c
import os
from dataclasses import astuple, dataclass
from functools import cache
from pathlib import Path
from typing import NamedTuple


@dataclass(frozen=True)
class Tuning:
    # Field order is shared with trail_create in apps/bridge.cpp.
    kp: int = 560
    ki: int = 20
    kd: int = 12
    peak: int = 500
    trim: int = 0
    search_white: int = 0
    sharp: int = 0
    adapt: int = 0

    def __post_init__(self):
        fields = astuple(self)
        if not all(type(x) is int and abs(x) <= 8192 for x in fields):
            raise ValueError("expected integer firmware settings")
        if any(x not in (0, 1) for x in fields[5:8]):
            raise ValueError("feature flags must be 0 or 1")


class Output(NamedTuple):
    left: int
    right: int
    brake: int
    phase: int
    fault: int
    mask: int
    error: int
    steering: int
    saturated: int


def _source_library(module: Path) -> Path | None:
    """Only a source checkout has a default build directory, never site-packages."""
    lab = module.resolve().parent.parent
    if lab.name != "lab":
        return None
    root = lab.parent
    if not (root / "CMakeLists.txt").is_file() or not (root / "apps/bridge.cpp").is_file():
        return None

    # A build directory or the library itself may be a link to another project.
    for suffix in (".so", ".dll", ".dylib"):
        candidate = (root / "build/host" / f"trail_sim{suffix}").resolve()
        if candidate.is_relative_to(root) and candidate.is_file():
            return candidate
    return None


@cache
def library():
    path = os.getenv("TRAIL_SIM_LIBRARY") or _source_library(Path(__file__))
    if not path:
        raise ValueError("build the host target and set TRAIL_SIM_LIBRARY")
    lib = c.CDLL(str(Path(path).resolve(strict=True)))
    vector = c.POINTER(c.c_int)
    geometry = c.POINTER(c.c_int16)
    lib.trail_create.argtypes = [vector, c.c_int, c.c_int, geometry, c.c_int]
    lib.trail_create.restype = c.c_void_p
    lib.trail_free.argtypes = [c.c_void_p]
    lib.trail_free.restype = None
    lib.trail_tick.argtypes = [c.c_void_p, c.c_int, c.c_bool, vector, c.c_int]
    lib.trail_tick.restype = c.c_bool
    if hasattr(lib, "trail_create_avoid"):
        lib.trail_create_avoid.argtypes = [vector, c.c_int, c.c_int, c.c_int, c.c_int, geometry, c.c_int]
        lib.trail_create_avoid.restype = c.c_void_p
        lib.trail_tick_range.argtypes = [c.c_void_p, c.c_int, c.c_bool, c.c_int, vector, c.c_int]
        lib.trail_tick_range.restype = c.c_bool
    return lib


class Controller:
    def __init__(self, cfg=Tuning(), mode="follow", *, side=1,
                 turn_ms=400, offset_ms=750, geometry=(-1000, -245, 245, 1000),
                 range_freshness_ms=300):
        if type(range_freshness_ms) is not int or not 1 <= range_freshness_ms <= 60000:
            raise ValueError("range freshness must be an integer in 1..60000 ms")
        if not isinstance(cfg, Tuning):
            raise ValueError("cfg must be a Tuning instance")
        parameters = (side, turn_ms, offset_ms)
        if mode == "avoid" and (
                any(type(value) is not int for value in parameters)
                or side not in (-1, 1) or not 10 <= turn_ms <= 1000
                or not 10 <= offset_ms <= 5000):
            raise ValueError("invalid detour direction or duration")
        if (not isinstance(geometry, (tuple, list)) or len(geometry) != 4
                or any(type(value) is not int or not -1000 <= value <= 1000 for value in geometry)
                or geometry[0] != -1000 or geometry[-1] != 1000
                or any(a >= b for a, b in zip(geometry, geometry[1:]))):
            raise ValueError("geometry must contain four ordered normalized probe positions")
        if mode not in ("follow", "step", "repeat", "avoid"):
            raise ValueError("unknown controller mode")
        self.lib = library()
        values = astuple(cfg)
        params = (c.c_int * len(values))(*values)
        positions = (c.c_int16 * 4)(*geometry)
        if mode == "avoid":
            if not hasattr(self.lib, "trail_create_avoid"):
                raise ValueError("rebuild the host library for obstacle simulation")
            self.ptr = self.lib.trail_create_avoid(params, len(values), side,
                                                  turn_ms, offset_ms, positions,
                                                  range_freshness_ms)
        else:
            key = ("follow", "step", "repeat").index(mode)
            self.ptr = self.lib.trail_create(params, len(values), key, positions, range_freshness_ms)
        if not self.ptr:
            raise ValueError("firmware rejected tuning or incompatible library")
        self.out = (c.c_int * len(Output._fields))()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.lib.trail_free(self.ptr)
        self.ptr = None

    def tick(self, mask, pressed=False, *, range_mm=None):
        # ctypes narrows Python integers before C++ can reject out-of-range values.
        if type(mask) is not int or not 0 <= mask <= 15:
            raise ValueError("expected a four-bit sensor mask")
        if type(pressed) is not bool:
            raise ValueError("pressed must be a boolean edge")
        if range_mm is None:
            logical_range = -1
        elif type(range_mm) is not int or not 0 <= range_mm <= 1_000_000:
            raise ValueError("range_mm must be a non-negative integer measurement")
        else:
            logical_range = range_mm
        if logical_range < 0:
            ok = self.lib.trail_tick(self.ptr, mask, pressed, self.out, len(self.out))
        else:
            ok = self.lib.trail_tick_range(self.ptr, mask, pressed, logical_range,
                                           self.out, len(self.out))
        if not ok:
            raise ValueError("invalid input or closed experiment")
        return Output(*self.out)
