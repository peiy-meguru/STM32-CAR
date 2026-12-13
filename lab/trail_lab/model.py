"""Orthographic camera and optional frame encoder. Requires the video extra."""
from math import cos, sin
import subprocess

from .mesh import parts

SIZE = 960, 540


def frame(points, mesh, row, width, camera):
    from PIL import Image, ImageDraw
    image = Image.new("RGB", SIZE, "#eeeae1")
    draw = ImageDraw.Draw(image)
    overhead = camera == "overhead"
    pitch = 0 if overhead else 0.91
    tilt, height = cos(pitch), sin(pitch)
    scale = 0.60 if overhead else 1.05
    # Rotate world points into the vehicle frame. The vehicle is always facing up.
    c, s = cos(row["angle"]), sin(row["angle"])

    def view(x, y, z=0):
        return 480 + y*scale, 356 - (x*tilt + z*height)*scale

    def local(x, y):
        dx, dy = x-row["x"], y-row["y"]
        return view(dx*c + dy*s, dy*c - dx*s)

    route = [local(x, y) for x, y in points]
    radius = max(1, round(scale*width/2))
    draw.line(route, fill="#383a40", width=2*radius)
    # Round joins prevent radial gaps between short segments on tight curves.
    for u, v in route:
        draw.ellipse((u-radius, v-radius, u+radius, v+radius), fill="#383a40")
    draw.ellipse((480-100*scale, 356-75*scale, 480+100*scale, 356+97*scale), fill="#b6b5b0")
    for _, color, face in sorted(mesh, key=lambda part: sum(x*height-z*tilt for x,y,z in part[2])
                                 / len(part[2]), reverse=True):
        draw.polygon([view(*v) for v in face], fill=color, outline="#192636")
    draw.rectangle((0, 0, 960, 50), fill="#16263b")
    draw.text((22, 18), f'TRAIL    {row["ms"]/1000:.2f} s     L {row["left"]:+4d}    R {row["right"]:+4d}'
              f'     offset {row["lateral_mm"]:+.1f} mm', fill="white")
    for i in range(4):
        color = "#66edcb" if row["mask"] & (1 << i) else "#435468"
        draw.ellipse((805+32*i, 17, 820+32*i, 32), fill=color)
    return image


def encode(folder, output, fps):
    import imageio_ffmpeg
    if output.exists() or output.suffix.lower() != ".mp4":
        raise ValueError("expected a new .mp4 file")
    subprocess.run([imageio_ffmpeg.get_ffmpeg_exe(), "-v", "error", "-n", "-framerate", str(fps),
                    "-i", str(folder / "%06d.png"), "-vcodec", "libx264", "-pix_fmt", "yuv420p",
                    "-movflags", "+faststart", str(output)], check=True)
    return {"bytes": output.stat().st_size}


def render(output, points, rows, plant, camera, fps, frames):
    video = output.suffix.lower() == ".mp4"
    folder = output.with_suffix(".frames") if video else output
    if output.exists() or fps > 100:
        raise ValueError("use a new path and 1..100 fps")
    folder.mkdir(parents=True)
    mesh = [(name, color, face) for name, color, faces in parts(plant.axle_mm, plant.lookahead_mm)
            for face in faces]
    count = (len(rows)*fps+99)//100
    for i in range(min(frames or count, count)):
        image = frame(points, mesh, rows[i*100//fps], plant.width_mm, camera)
        image.save(folder / f"{i:06d}.png")
    if video:
        encode(folder, output, fps)
