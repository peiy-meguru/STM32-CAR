"""Standalone SVG: preserve the same scale on both spatial axes."""


def plot(path, points, rows):
    route = [(r["x"], r["y"]) for r in rows]
    xs, ys = zip(*(points + route))
    scale = min(880 / max(1, max(xs)-min(xs)), 280 / max(1, max(ys)-min(ys)))
    cx, cy = (min(xs)+max(xs))/2, (min(ys)+max(ys))/2
    svg = ['<svg xmlns="http://www.w3.org/2000/svg" width="960" height="640" viewBox="0 0 960 640">',
           '<rect width="960" height="640" fill="#fafaf8"/>',
           '<g font-family="sans-serif" fill="#283346" font-size="15">']

    def draw(points, color, width=2):
        line = " ".join(f"{x:.2f},{y:.2f}" for x, y in points)
        svg.append(f'<polyline fill="none" stroke="{color}" stroke-width="{width}" points="{line}"/>')

    def label(x, y, text):
        svg.append(f'<text x="{x}" y="{y}">{text}</text>')

    label(40, 30, "Course (grey) / axle trajectory (teal)")
    for line, color, width in [(points, "#cdd1da", 8), (route, "#047e73", 3)]:
        draw([(480+(x-cx)*scale, 180+(y-cy)*scale) for x, y in line], color, width)
    for y, fields, title in [(420, ["lateral_mm"], "Cross-track error (mm)"),
                             (550, ["left", "right"], "PWM (permille): left (teal), right (orange)")]:
        peak = max(1, max(abs(r[k]) for k in fields for r in rows))
        label(40, y-55, f"{title}   ±{peak:.1f}")
        draw([(40, y), (920, y)], "#cdd1da", 1)
        for key, color in zip(fields, ["#047e73", "#cf591d"]):
            draw([(40+880*i/max(1, len(rows)-1), y-44*r[key]/peak) for i, r in enumerate(rows)], color)
    label(40, 625, f'0 – {rows[-1]["ms"]} ms')
    svg.append("</g></svg>")
    with path.open("x", encoding="utf-8") as out:
        out.write("\n".join(svg))
