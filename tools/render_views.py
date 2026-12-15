"""Render the pictures in docs/ with ARGoS's headless frame grabbing; no window opens.

Usage:
    python3 tools/render_views.py BUILD_DIR

BUILD_DIR holds the built plugin; argos3 needs Qt-OpenGL. Writes docs/views/rosbot2-<view>.png,
the robot from eight sides 25 degrees above the floor and from straight above, and
docs/rosbot2-example.png, the example after 15 simulated seconds, closer than its own camera.
"""
import math
import os
import pathlib
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import zlib

REPO = pathlib.Path(__file__).resolve().parent.parent

VIEW = """<?xml version="1.0" ?>
<argos-configuration>
  <framework><system threads="0" /><experiment length="0.1" ticks_per_second="10" random_seed="1" /></framework>
  <controllers>
    <lua_controller id="still"><actuators /><sensors /><params script="{work}/still.lua" /></lua_controller>
  </controllers>
  <arena size="10, 10, 1" center="0,0,0.5">
    <rosbot2 id="rb0"><body position="0,0,0" orientation="0,0,0" /><controller config="still" /></rosbot2>
  </arena>
  <physics_engines><dynamics2d id="dyn2d" /></physics_engines>
  <media />
  <visualization>
    <qt-opengl>
      <camera><placements>
        <placement index="0" position="{position}" look_at="0,0,0.1" up="{up}" lens_focal_length="40" />
      </placements></camera>
    </qt-opengl>
  </visualization>
</argos-configuration>
"""


def compress_png(src, dst):
    """ARGoS writes PNGs uncompressed: deflate the image data again, which keeps every pixel."""
    data, chunks, idat, pos = src.read_bytes(), [], b"", 8
    while pos < len(data):
        (length,) = struct.unpack(">I", data[pos:pos + 4])
        kind, body = data[pos + 4:pos + 8], data[pos + 8:pos + 8 + length]
        pos += 12 + length
        if kind == b"IDAT":
            if not idat:
                chunks.append(None)  # where the image data goes
            idat += body
        else:
            chunks.append((kind, body))
    packed = zlib.compress(zlib.decompress(idat), 9)
    out = data[:8]
    for kind, body in (c or (b"IDAT", packed) for c in chunks):
        out += struct.pack(">I", len(body)) + kind + body + struct.pack(">I", zlib.crc32(kind + body))
    dst.write_bytes(out)


def grab(config_text, work, name, frame_rate, build):
    """Run argos3 on config_text, grabbing frames headless; return the last frame."""
    frames = work / f"frames_{name}"
    frames.mkdir()
    config_text = config_text.replace(
        "<qt-opengl>",
        f'<qt-opengl autoplay="true">\n<frame_grabbing directory="{frames}" base_name="f_" format="png" '
        f'quality="100" headless_grabbing="true" headless_frame_size="1600x1200" headless_frame_rate="{frame_rate}" />')
    config = work / f"{name}.argos"
    config.write_text(config_text)
    run = subprocess.run(["argos3", "-n", "-c", str(config)], cwd=work, capture_output=True, text=True,
                         timeout=300, env=dict(os.environ, QT_QPA_PLATFORM="offscreen", ARGOS_PLUGIN_PATH=str(build)))
    shots = sorted(frames.glob("f_*.png"))
    if run.returncode != 0 or not shots:
        sys.exit(f"{name}: argos3 exited with {run.returncode}\n{run.stdout[-1000:]}{run.stderr[-1000:]}")
    return shots[-1]


def main(build):
    work = pathlib.Path(tempfile.mkdtemp(prefix="rosbot2-render-"))
    try:
        (work / "still.lua").write_text("function init() end\nfunction step() end\n"
                                        "function reset() end\nfunction destroy() end\n")
        views = REPO / "docs" / "views"
        views.mkdir(parents=True, exist_ok=True)
        distance, elevation = 0.6, math.radians(25)
        cameras = {name: (f"{distance * math.cos(elevation) * math.cos(math.radians(azimuth)):.4f},"
                          f"{distance * math.cos(elevation) * math.sin(math.radians(azimuth)):.4f},"
                          f"{0.1 + distance * math.sin(elevation):.4f}", "0,0,1")
                   for name, azimuth in [("front", 0), ("front-left", 45), ("left", 90), ("rear-left", 135),
                                         ("rear", 180), ("rear-right", 225), ("right", 270), ("front-right", 315)]}
        cameras["top"] = (f"0,0,{0.1 + distance}", "1,0,0")  # the robot's front points up in the picture
        for name, (position, up) in cameras.items():
            shot = grab(VIEW.format(work=work, position=position, up=up), work, name, 1, build)
            compress_png(shot, views / f"rosbot2-{name}.png")
        for example in (REPO / "examples").glob("rosbot2_avoidance.*"):
            shutil.copy(example, work)
        text = (work / "rosbot2_avoidance.argos").read_text()
        text = re.sub(r'length="\d+"', 'length="15"', text)
        text = re.sub(r'lens_focal_length="\d+"', 'lens_focal_length="35"', text)
        compress_png(grab(text, work, "example", 150, build), REPO / "docs" / "rosbot2-example.png")
    finally:
        shutil.rmtree(work, ignore_errors=True)


if __name__ == "__main__":
    main(pathlib.Path(sys.argv[1]).resolve())
