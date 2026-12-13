"""Small parametric mesh, millimetres, +X forward, +Y right, +Z up."""
from math import cos, pi, sin


def extrude(polygon, axis):
    cap = [(x+axis[0], y+axis[1], z+axis[2]) for x, y, z in polygon]
    yield polygon[::-1]
    yield cap
    for i in range(len(cap)):
        yield [polygon[i-1], polygon[i], cap[i], cap[i-1]]


def box(x, y, z, length, width, height):
    base = [(x+i*length/2, y+j*width/2, z) for i, j in [(-1,-1), (1,-1), (1,1), (-1,1)]]
    return extrude(base, (0, 0, height))


def wheel(x, y, radius, width):
    rim = [(x + radius*cos(i*pi/10), y-width/2, 33 - radius*sin(i*pi/10)) for i in range(20)]
    return extrude(rim, (0, width, 0))


def parts(axle, reach):
    half = axle * 0.38
    nose = [(-100, -half, 33), (40, -half, 33)]
    nose += [(40+32*cos(i*pi/12), half*sin(i*pi/12), 33) for i in range(-5, 7)]
    nose.append((-100, half, 33))
    yield "chassis", "#00877c", extrude(nose, (0, 0, 6))
    yield "battery", "#353b4e", box(-58, 0, 39, 68, 64, 24)
    yield "board", "#245d94", box(14, 0, 45, 68, 73, 6)
    yield "processor", "#21273d", box(10, 0, 51, 25, 25, 4)
    yield "bar", "#d69222", box(reach, 0, 15, 18, 110, 6)
    yield "support", "#474d5c", box(reach/2, 0, 21, reach, 14, 12)
    for i, y in enumerate((-49, -12, 12, 49)):
        yield f"probe{i}", "#fff2ba", box(reach, y, 21, 10, 8, 3)
    for i, (x, y) in enumerate((x, y) for x in (-65, 22) for y in (-axle/2, axle/2)):
        yield f"motor{i}", "#c57f24", box(x, y/2, 16, 36, axle/2, 16)
        yield f"tire{i}", "#222636", wheel(x, y, 33, 21)
        yield f"hub{i}", "#edb744", wheel(x, y, 18, 24)


def export(path, axle=130, reach=60):
    with path.open("x", encoding="ascii") as out:
        index = 1
        for name, _, faces in parts(axle, reach):
            out.write(f"o {name}\n")
            for face in faces:
                for x, y, z in face:
                    out.write(f"v {x:.4f} {y:.4f} {z:.4f}\n")
                out.write("f " + " ".join(str(index+i) for i in range(len(face))) + "\n")
                index += len(face)
    return {"vertices": index-1}
