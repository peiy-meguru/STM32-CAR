"""Arc-length tracks, millimetres. Positive lateral distance is to the right."""
from math import cos, sin
from random import Random

# Each segment is (length, signed radius). Zero radius denotes a straight.
TRACKS = {
    "straight": [(3000, 0)],
    "entry_r400": [(450, 0), (600, 400), (1600, 0)],
    "left": [(450, 0), (600, -400), (1600, 0)],
    "mixed": [(600, 0), (900, -250), (300, 0), (900, 250)],
    "s": [(350, 0), (450, 400), (900, -400), (450, 400), (600, 0)],
    "random": [],
}


def centerline(name, seed=0):
    rng = Random(seed)
    segments = TRACKS[name] or [(400, rng.choice([0, 350, -350, 600, -600])) for _ in range(8)]
    x = y = heading = 0.0
    points = [(x, y)]
    for length, radius in segments:
        for start in range(0, length, 5):
            step = min(5, length - start)
            turn = step / radius if radius else 0
            x += step * cos(heading + turn / 2)
            y += step * sin(heading + turn / 2)
            heading += turn
            points.append((x, y))
    return points


def project(points, hint, x, y):
    """Stay on the local branch even where two parts of a course run close."""
    def distance(i):
        a, b = points[i]
        return (x-a)**2 + (y-b)**2

    i = max(0, min(len(points)-1, hint))
    for direction in (1, -1):
        while 0 <= i+direction < len(points) and distance(i+direction) < distance(i):
            i += direction
    a, b = points[i]
    u, v = points[max(i-1, 0)]
    w, z = points[min(i+1, len(points)-1)]
    scale = 5 if i in (0, len(points)-1) else 10
    return i, ((w-u)*(y-b) - (z-v)*(x-a)) / scale
