"""Render a completed G1 surrogate-block experiment without running Isaac.

    ../G1-GenieSim/.probe/bin/python -B g1_movie.py results/TRIAL media
    ../G1-GenieSim/.probe/bin/python -B g1_movie.py results/TRIAL full --height 1080 --speed 1

Requires a run recorded with --replay. Use the local environment containing
usd-core, ModernGL (EGL), Pillow and NumPy, plus ffmpeg on PATH. Robot mesh
transforms come from measured.usdc. The original USD recorder omits /Sort
rigid bodies, so block transforms come from the corresponding PhysX log rows.
No planned trajectory, command interpolation or object re-positioning is used.
"""

from __future__ import annotations

import argparse
from functools import lru_cache
import hashlib
import json
import math
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

import numpy as np


FPS = 30
END_SECONDS = 3
PAPER, INK, MINT, MUTED, CORAL = "#f7faf6", "#102e32", "#91e6cb", "#b7cfcc", "#ffae84"
OVERVIEW = (20, 116, 674, 449)
TABLE = (706, 116, 554, 449)


def require(ok, message):
    if not ok:
        raise ValueError(message)


def read_run(folder):
    plan_bytes = (folder / "plan.json").read_bytes()
    plan = json.loads(plan_bytes)
    summary = json.loads((folder / "summary.json").read_bytes())
    require(summary["mode"] == "surrogate_bins" and summary["complete"] is True,
            "A completed surrogate_bins run is required, including failures")
    require(summary["physical_robot_commands"] == 0 and summary["cloud_calls"] == 0,
            "Expected a local simulation with a previously recorded assignment")
    require(hashlib.sha256(plan_bytes).hexdigest() == summary["plan_sha256"], "Plan hash differs")
    for key in ("decision", "ids", "counterfactual", "open_control"):
        require(plan[key] == summary[key], f"Plan and summary disagree on {key}")
    require(len(plan["ids"]) == 4 and set(plan["ids"]) == set(summary["items"]) == set("1234"),
            "Expected four matching block IDs")
    hz = summary["hz"]
    require(hz > 0 and hz % FPS == 0, "Physics rate must be a positive multiple of 30 Hz")
    stride = int(hz // FPS)
    rows, rest = [], None
    count = 0
    with (folder / "steps.jsonl").open(encoding="utf-8") as stream:
        for i, line in enumerate(stream):
            row = json.loads(line)
            count += 1
            require(abs(row["t"] - count/hz) < 1e-6, f"Missing or shifted log step {count}")
            if row["phase"] == "initial_settle":
                rest = {k: row["scene"][k][2] for k in plan["ids"]}
            # run_isaac.py captures after fetch_results, BEFORE incrementing i.
            # The first USD time code therefore corresponds to log row zero.
            if i % stride == 0:
                rows.append({k: row[k] for k in ("t", "item", "hand", "phase", "both", "scene", "tips")})
    require(count == summary["steps"] and abs(summary["simulation_s"] - count/hz) < 1e-6,
            "Step count or simulation duration differs from the summary")
    require(rest and rows, "No settled reference heights or capture rows")
    require((folder / "measured.usdc").is_file(), "Missing measured.usdc. Record the run with --replay.")
    return plan, summary, rows, rest


def block_transform(pose, size):
    """PhysX [x,y,z,qx,qy,qz,qw] to a scaled unit cube, column-vector convention."""
    values = np.asarray(pose, float)
    require(values.shape == (7,) and np.isfinite(values).all(), "Invalid block pose")
    x, y, z, w = values[3:]
    n = x*x + y*y + z*z + w*w
    require(.99 < n < 1.01, "Invalid block quaternion")
    rotation = np.eye(3) + 2/n*np.array([
        [-y*y-z*z, x*y-z*w, x*z+y*w],
        [x*y+z*w, -x*x-z*z, y*z-x*w],
        [x*z-y*w, y*z+x*w, -x*x-y*y]])
    m = np.eye(4)
    m[:3, :3] = rotation @ np.diag(size)
    m[:3, 3] = values[:3]
    return m


def unit(vector):
    return vector / np.linalg.norm(vector)


def view_matrix(eye, center):
    forward = unit(np.subtract(center, eye))
    right = unit(np.cross(forward, [0., 0., 1.]))
    view = np.eye(4)
    view[:3, :3] = [right, np.cross(right, forward), -forward]
    view[:3, 3] = -view[:3, :3] @ eye
    return view


def ortho(eye, center, height, aspect):
    proj = np.diag([2/(height*aspect), 2/height, -2/10., 1.])
    proj[2, 3] = -1.
    return proj @ view_matrix(eye, center)


def camera_fit(eye, center, corners, rect, margin):
    """Frame the physical bounding corners in an orthographic camera."""
    view = view_matrix(eye, center)
    points = np.asarray(corners) @ view[:3, :3].T + view[:3, 3]
    span = np.ptp(points[:, :2], axis=0)
    offset = (points[:, :2].max(axis=0) + points[:, :2].min(axis=0))/2
    shift = view[:2, :3].T @ offset
    ratio = rect[2]/rect[3]
    height = margin*max(span[1], span[0]/ratio)
    return ortho(eye+shift, center+shift, height, ratio), tuple(eye+shift), rect


def packed(matrix):
    return np.asarray(matrix.T, dtype="f4").tobytes()


_CUBE = np.array([[x, y, z] for z in (-.5, .5) for y in (-.5, .5) for x in (-.5, .5)], "f4")
_FACES = np.array([[0, 1, 3, 2], [4, 5, 7, 6], [0, 1, 5, 4],
                   [2, 3, 7, 6], [0, 2, 6, 4], [1, 3, 7, 5]], "u4")


def mesh_arrays(prim, geom):
    if prim.IsA(geom.Cube):
        f = _FACES[:, [0, 1, 2, 2, 3, 0]].ravel()
        return _CUBE * float(geom.Cube(prim).GetSizeAttr().Get()), f
    mesh = geom.Mesh(prim)
    points = np.asarray(mesh.GetPointsAttr().Get(), dtype="f4")
    indices = np.asarray(mesh.GetFaceVertexIndicesAttr().Get(), dtype="u4")
    counts = np.asarray(mesh.GetFaceVertexCountsAttr().Get(), dtype=int)
    if not np.all(counts == 3):
        # USD's rigid visual assets are primarily triangles, with some quads.
        starts = np.cumsum(counts) - counts
        parts = [np.stack((indices[starts[counts > j]], indices[starts[counts > j]+j-1],
                           indices[starts[counts > j]+j]), axis=-1)
                 for j in range(2, int(counts.max()))]
        indices = np.concatenate(parts).ravel()
    return points, indices


def robot_colour(path):
    if "/gripper" in path:
        return (.18, .255, .29)
    if any(name in path for name in ("link2/", "link4/", "link6/", "base_link/")):
        return (.34, .445, .50)
    return (.82, .87, .90)


VERTEX = """#version 330
in vec3 pos;
uniform mat4 model, vp;
out vec3 world;
void main() {
    vec4 p = model * vec4(pos, 1.);
    world = p.xyz;
    gl_Position = vp * p;
}
"""
FRAGMENT = """#version 330
in vec3 world;
out vec4 frag;
uniform vec3 colour, eye, light;
uniform mat4 shadow_vp;
uniform sampler2DShadow shadow_map;
float visibility(vec3 n) {
    vec4 clip = shadow_vp * vec4(world + .00065*n, 1.);
    vec3 p = clip.xyz / clip.w * .5 + .5;
    if (any(lessThan(p,vec3(0.))) || any(greaterThan(p,vec3(1.)))) return 1.;
    float sum = 0.;
    vec2 step_uv = 1. / vec2(textureSize(shadow_map, 0));
    for (int x=-1; x<=1; ++x) for (int y=-1; y<=1; ++y)
        sum += texture(shadow_map, vec3(p.xy + vec2(x,y)*step_uv, p.z - .00015));
    return sum / 9.;
}
void main() {
    vec3 n = normalize(cross(dFdx(world), dFdy(world)));
    vec3 v = normalize(eye - world);
    if (dot(n,v)<0.) n = -n;
    float sun = visibility(n);
    float key = max(0., dot(n,light));
    float bounce = max(0., dot(n,normalize(vec3(-.45,.85,.45))));
    float lighting = .53 + .10*n.z + .17*bounce + .42*key*sun;
    float highlight = .12*pow(max(0.,dot(n,normalize(v+light))),46.)*sun;
    float rim = .09*pow(1.-max(0.,dot(v,n)),3.);
    frag = vec4(colour * lighting + vec3(highlight+rim), 1.);
}
"""


class Scene:
    """Offscreen studio shading of the recorded G1 visual meshes and fixtures."""

    def __init__(self, folder, plan, rows, scale):
        import moderngl as gl
        from pxr import Usd, UsdGeom
        self.usd, self.geom = Usd, UsdGeom
        self.scale = scale
        self.plan = plan
        self.stage = stage = Usd.Stage.Open(str((folder/"measured.usdc").resolve()))
        require(stage and stage.GetStartTimeCode() == 0 and stage.GetEndTimeCode() == len(rows)-1
                and stage.GetTimeCodesPerSecond() == FPS, "USD time range disagrees with the physics log")
        self.ctx = ctx = gl.create_context(standalone=True, backend="egl")
        print("EGL:", ctx.info["GL_RENDERER"], flush=True)
        self.size = (int(1280*scale), int(720*scale))
        ctx.enable(gl.DEPTH_TEST)
        self.frame = ctx.simple_framebuffer(self.size, components=3, samples=4)
        self.resolved = ctx.simple_framebuffer(self.size, components=3)
        self.depth = ctx.depth_texture((2048, 2048))
        self.depth.compare_func = "<="
        self.depth.repeat_x = self.depth.repeat_y = False
        self.depth.filter = (gl.LINEAR, gl.LINEAR)
        self.shadow = ctx.framebuffer(depth_attachment=self.depth)
        self.shader = ctx.program(vertex_shader=VERTEX, fragment_shader=FRAGMENT)
        self.depth_shader = ctx.program(vertex_shader=VERTEX, fragment_shader="#version 330\nvoid main() {}")
        self.parts, self.blocks, self.bins = [], {}, {}
        bounds = []
        cache = UsdGeom.XformCache(Usd.TimeCode(0))
        for p in Usd.PrimRange.Stage(stage, Usd.TraverseInstanceProxies()):
            path = str(p.GetPath())
            robot = path.startswith("/G1/") and "/visuals/" in path and p.IsA(UsdGeom.Mesh)
            fixture = path.startswith("/Sort/") and p.IsA(UsdGeom.Cube)
            if not (robot or fixture) or "/collisions/" in path or "/lowpoly/" in path:
                continue
            if UsdGeom.Imageable(p).ComputeVisibility() == "invisible":
                continue
            points, faces = mesh_arrays(p, UsdGeom)
            vbo = ctx.buffer(points.astype("f4").tobytes())
            ibo = ctx.buffer(faces.tobytes())
            vaos = [ctx.vertex_array(shader, [(vbo, "3f", "pos")], ibo)
                    for shader in (self.depth_shader, self.shader)]
            first = np.asarray(cache.GetLocalToWorldTransform(p)).T
            block = None
            if robot:
                colour = robot_colour(path)
            else:
                colour = tuple(map(float, UsdGeom.Cube(p).GetDisplayColorAttr().Get()[0]))
                if path.startswith("/Sort/Block_"):
                    block = p.GetName().removeprefix("Block_")
                    self.blocks[block] = colour
                    require(np.allclose(np.linalg.norm(first[:3, :3], axis=0), plan["size_m"], atol=1e-5),
                            f"USD and logged dimensions disagree on block {block}")
                elif path.endswith("/Floor"):
                    self.bins[p.GetParent().GetName().removeprefix("Bin_")] = first[:3, 3]
                elif path == "/Sort/Table":
                    self.table = _CUBE @ first[:3, :3].T + first[:3, 3]
            lo, hi = points.min(axis=0), points.max(axis=0)
            corners = (lo+hi)/2 + _CUBE*(hi-lo)
            bounds.extend(corners @ first[:3, :3].T + first[:3, 3])
            self.parts.append((p, vaos, colour, block))
        require(set(self.blocks) == set(plan["ids"]) and set(self.bins) == set(plan["labels"])
                and hasattr(self, "table") and len(self.parts) > 45, "Incomplete recorded scene")
        self.tips = {h: stage.GetPrimAtPath(f"/G1/gripper_{h}_center_link") for h in ("l", "r")}
        require(all(self.tips.values()), "Missing recorded G1 gripper frames")
        for row in rows:
            bounds.extend(row["tips"].values())
        bounds = np.array(bounds)
        center = (bounds.max(axis=0)+bounds.min(axis=0))/2
        table = self.table.mean(axis=0)
        # The plan's semantic order can differ from the spatial bin order.
        span = np.ptp(np.asarray(list(self.bins.values())), axis=0)
        right = np.array([0., -1., 0.]) if span[1] > span[0] else np.array([1., 0., 0.])
        up = np.cross([0., 0., 1.], right)
        self.cameras = [
            camera_fit(center + [2., 1.33, 1.07], center, bounds, OVERVIEW, 1.11),
            camera_fit(table - .001*up + [0., 0., 1.85], table, self.table, TABLE, 1.11),
        ]
        # Nearly vertical from the robot side. World +X points up in the
        # unlabelled RGB frame, +Y to image left. Keep all recorded meshes.
        target = table + [.145, 0., .055]
        eye = target + [-.001, 0., 1.35]
        zoom = 2*1.35/1.10
        projection = np.array([[zoom, 0., 0., 0.], [0., zoom*16/9, 0., 0.],
                               [0., 0., -1.002, -.04004], [0., 0., -1., 0.]])
        self.input_camera = (projection @ view_matrix(eye, target), tuple(eye), (0, 0, 1280, 720))
        vp = self.cameras[1][0]
        self.bin_order = sorted(self.bins, key=lambda k: (vp @ np.r_[self.bins[k], 1.])[0])
        light = unit(np.array([.58, -.46, 1.]))
        extent = np.linalg.norm(np.ptp(bounds, axis=0))*1.04
        self.light_vp = packed(ortho(center+3*light, center, extent, 1.))
        self.shader["light"].value = tuple(light)
        self.shader["shadow_vp"].write(self.light_vp)
        self.shader["shadow_map"].value = 0
        print("Recorded visual parts:", len(self.parts), flush=True)

    def render(self, index, row, *, clean=False):
        from PIL import Image
        cache = self.geom.XformCache(self.usd.TimeCode(index))
        for hand, prim in self.tips.items():
            tip = np.array(cache.GetLocalToWorldTransform(prim).ExtractTranslation())
            require(np.linalg.norm(tip - row["tips"][hand]) < .0005,
                    f"Recorded USD and gripper log diverge at capture {index}, side {hand}")
        transforms = [packed(block_transform(row["scene"][k], self.plan["size_m"]) if k else
                             np.asarray(cache.GetLocalToWorldTransform(p)).T) for p, _, _, k in self.parts]
        self.shadow.use()
        self.shadow.clear(depth=1.)
        self.depth_shader["vp"].write(self.light_vp)
        for (_, vaos, _, _), transform in zip(self.parts, transforms):
            self.depth_shader["model"].write(transform)
            vaos[0].render()
        self.frame.use()
        self.frame.clear(.88, .91, .91)
        self.depth.use(location=0)
        for vp, eye, rect in ([self.input_camera] if clean else self.cameras):
            x, y, w, h = [round(q*self.scale) for q in rect]
            self.ctx.viewport = (x, self.size[1]-y-h, w, h)
            self.shader["eye"].value = eye
            self.shader["vp"].write(packed(vp))
            for (_, vaos, colour, _), transform in zip(self.parts, transforms):
                self.shader["model"].write(transform)
                self.shader["colour"].value = colour
                vaos[1].render()
        self.ctx.copy_framebuffer(self.resolved, self.frame)
        image = Image.frombytes("RGB", self.size, self.resolved.read(components=3, alignment=1))
        image = image.transpose(Image.Transpose.FLIP_TOP_BOTTOM)
        return image.resize((960, 540), Image.Resampling.LANCZOS) if clean else image


@lru_cache(maxsize=24)
def font(size, face):
    from PIL import ImageFont
    root = Path("/usr/share/fonts/truetype/dejavu")
    suffix = {"regular": "", "bold": "-Bold", "mono": "Mono"}[face]
    return ImageFont.truetype(str(root / ("DejaVuSans"+suffix+".ttf")), size)


def annotate(image, row, summary, plan, rest, scene, speed, final=False):
    from PIL import ImageDraw
    draw = ImageDraw.Draw(image)
    scale = scene.scale

    def coords(*values):
        return tuple(round(v*scale) for v in values)

    def label(x, y, text, size=17, colour=PAPER, face="regular", anchor="lm"):
        draw.text(coords(x, y), text, fill=colour, font=font(round(size*scale), face), anchor=anchor)

    def box(x0, y0, x1, y1, colour):
        draw.rectangle(coords(x0, y0, x1, y1), fill=colour)

    # Reserve a permanent simulation label even when a frame is used alone.
    box(0, 0, 1280, 72, INK)
    box(24, 23, 52, 28, MINT)
    draw.polygon([coords(*p) for p in [(24, 32), (30, 32), (30, 38), (38, 45),
                                      (46, 38), (46, 32), (52, 32), (52, 41),
                                      (38, 53), (24, 41)]], fill=MINT)
    draw.ellipse(coords(35, 32, 41, 38), fill=CORAL)
    label(66, 37, "Embodive", 26, PAPER, "bold")
    box(227, 22, 228, 52, "#466464")
    label(249, 37, "AgiBot G1   /   Block sorting", 22)
    label(733, 37, "SIMULATION REPLAY", 18, MINT, "bold")
    label(1255, 37, f'PhysX  {summary["hz"]} Hz   ·   {speed:g}×', 18, MUTED, "mono", "rm")
    # Titles and bin key stay outside the rendered geometry.
    box(0, 72, 1280, 115, PAPER)
    box(0, 115, 19, 565, PAPER)
    box(694, 115, 705, 565, PAPER)
    box(1260, 115, 1280, 565, PAPER)
    box(0, 565, 1280, 586, PAPER)
    label(24, 95, "G1  /  OVERVIEW", 15, INK, "mono")
    label(709, 95, "TABLE  /  BIN ORDER", 15, INK, "mono")
    label(1254, 95, "    ·    ".join(s.upper() for s in scene.bin_order), 15, INK, "bold", "rm")

    box(0, 580, 1280, 720, INK)
    percent = 1. if final else row["t"] / summary["simulation_s"]
    box(0, 578, 1280, 582, "#5c797a")
    box(0, 578, 1280*percent, 582, MINT)
    if final:
        metrics = [
            ("MEASURED PICKS", f'{summary["measured_picks"]} of 4'),
            ("TRANSPORTED", f'{summary["transported"]} of 4'),
            ("PLACED", f'{summary["placed"]} of 4'),
            ("RETURNED HOME", "Yes" if summary["home"] else "No"),
            ("SIM TIME", f'{summary["simulation_s"]:.2f} s'),
        ]
    else:
        item = row["item"]
        hand = {"l": "LEFT", "r": "RIGHT"}[row["hand"]]
        phase = row["phase"].replace("_", " ").capitalize()
        target = summary["items"][item]["requested_bin"]
        height = 1000*(row["scene"][item][2]-rest[item])
        metrics = [
            (hand+" ARM", phase),
            ("BLOCK   →   BIN", f'{item}   →   {target.capitalize()}'),
            ("LIFT FROM REST", f'{height:+.1f} mm'),
            ("TWO-PAD CONTACT", "Yes" if row["both"] else "No"),
            ("SIM TIME", f'{row["t"]:.2f} s'),
        ]
    for i, (x, (key, value)) in enumerate(zip((26, 306, 569, 810, 1094), metrics)):
        if i:
            box(x-22, 605, x-21, 655, "#355357")
        label(x, 609, key, 15, MUTED, "mono")
        if i == 1 and not final:
            colour = tuple(round(255*c) for c in scene.blocks[item])
            draw.rounded_rectangle(coords(x, 632, x+21, 653), radius=round(4*scale), fill=colour)
            x += 32
        accent = final or (i == 3 and row["both"])
        label(x, 643, value, 22, MINT if accent else PAPER, "bold")
    box(25, 672, 1255, 673, "#355357")
    mode = "Recorded assignment"
    if plan["counterfactual"]:
        mode = "Counterfactual assignment"
    if plan["open_control"]:
        mode = "Open-gripper control"
    label(26, 696, f'{mode}   {plan["decision"]}', 16, CORAL, "mono")
    label(1254, 696, "Surrogate blocks   ·   Fixture-based IK   ·   No live model or hardware commands",
          16, MUTED, "regular", "rm")


def movie(folder, destination, height, speed, *, input_only=False):
    plan, summary, rows, rest = read_run(folder)
    scale = height/720
    scene = Scene(folder, plan, rows, scale)
    indices = list(range(0, len(rows), speed))
    if indices[-1] != len(rows)-1:
        indices.append(len(rows)-1)
    seconds = len(indices)/FPS + END_SECONDS
    if height == 720:
        # A VBV cap keeps even long trials below the upload budget, with
        # allowance for an initial burst and MP4 container overhead.
        rate = min(1300, int(8*8500/(seconds+2)))
        quality = ["-crf", "17", "-maxrate", f"{rate}k", "-bufsize", f"{2*rate}k"]
    else:
        quality = ["-crf", "16"]
    destination.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=destination) as temp:
        # Always derive the clean view directly from the first recorded sample.
        # It has no UI, job order, contact hints or numeric overlays.
        photo = Path(temp) / "g1_input.jpg"
        scene.render(0, rows[0], clean=True).save(photo, quality=95, subsampling=0)
        target = photo.replace(destination / photo.name)
        print(f"{target}  {target.stat().st_size:,} bytes", flush=True)
        if input_only:
            return
        output = Path(temp) / "g1_sort.mp4"
        poster = Path(temp) / "g1_cover.png"
        cmd = [
            "ffmpeg", "-hide_banner", "-loglevel", "error", "-nostdin", "-y",
            "-f", "rawvideo", "-pixel_format", "rgb24", "-video_size", f"{int(1280*scale)}x{height}",
            "-framerate", str(FPS), "-i", "pipe:0", "-an", "-c:v", "libx264",
            "-threads", "4", "-preset", "medium", *quality,
            "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(output),
        ]
        with subprocess.Popen(cmd, stdin=subprocess.PIPE) as ff:
            for number, index in enumerate(indices):
                row = rows[index]
                image = scene.render(index, row)
                annotate(image, row, summary, plan, rest, scene, speed)
                if number == 0:
                    image.save(poster, optimize=True)
                if number % 120 == 0:
                    print(f"Frame {number+1} / {len(indices)}", flush=True)
                ff.stdin.write(image.tobytes())
            # Hold the final sampled pose behind the run's actual outcome.
            annotate(image, row, summary, plan, rest, scene, speed, final=True)
            final_pixels = image.tobytes()
            for _ in range(FPS*END_SECONDS):
                ff.stdin.write(final_pixels)
            ff.stdin.close()
        if ff.returncode:
            raise subprocess.CalledProcessError(ff.returncode, cmd)
        if height == 720:
            require(output.stat().st_size < 9_000_000, "Video exceeds the 9 MB publishing budget")
        for path in (output, poster):
            target = path.replace(destination / path.name)
            print(f"{target}  {target.stat().st_size:,} bytes")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path, help="Complete experiment directory with measured.usdc")
    parser.add_argument("output", type=Path, help="Destination for g1_sort.mp4 and g1_cover.png")
    parser.add_argument("--height", type=int, choices=[720, 1080], default=720)
    parser.add_argument("--speed", type=float, choices=[1., 2., 3., 4.], default=2.)
    parser.add_argument("--input-only", action="store_true", help="Only render the clean first-frame JPEG")
    args = parser.parse_args()
    movie(args.run, args.output, args.height, int(args.speed), input_only=args.input_only)


if __name__ == "__main__":
    main()
