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
    swap: int = 0
    left_scale: int = 1000
    right_scale: int = 1000

    def __post_init__(self):
        fields = astuple(self)
        if not all(isinstance(x, int) and abs(x) <= 8192 for x in fields):
            raise ValueError("expected integer firmware settings")
        if any(x not in (0, 1) for x in fields[5:9]):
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
    lib.trail_create.argtypes = [vector, c.c_int, c.c_int]
    lib.trail_create.restype = c.c_void_p
    lib.trail_free.argtypes = [c.c_void_p]
    lib.trail_free.restype = None
    lib.trail_tick.argtypes = [c.c_void_p, c.c_int, c.c_bool, vector, c.c_int]
    lib.trail_tick.restype = c.c_bool
    return lib


class Controller:
    def __init__(self, cfg=Tuning(), mode="follow"):
        self.lib = library()
        values = astuple(cfg)
        key = ("follow", "step", "repeat").index(mode)
        self.ptr = self.lib.trail_create((c.c_int * len(values))(*values), len(values), key)
        if not self.ptr:
            raise ValueError("firmware rejected tuning or incompatible library")
        self.out = (c.c_int * len(Output._fields))()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.lib.trail_free(self.ptr)
        self.ptr = None

    def tick(self, mask, pressed=False):
        if not self.lib.trail_tick(self.ptr, mask, pressed, self.out, len(self.out)):
            raise ValueError("invalid mask or closed experiment")
        return Output(*self.out)
