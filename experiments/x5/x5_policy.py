"""Offline RGB-to-joint planner for the dual ARX X5 simulation.

Only a language-grounded detection or point, current proprioception, camera
calibration and an X5 URDF are consumed. This module does not execute actions.
Stop at info["probe_end"] to inspect a fresh observation after the test lift.
Monocular height and contact estimates are hypotheses, not depth measurements.
"""

from __future__ import annotations

from io import BytesIO
from math import acos, cos, hypot, pi, sin
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

if __package__:
    from .x5_motion import HZ, TABLE_Z, Unreachable, X5Model
    from .x5_perception import _component, _foreground, propose_grasps
else:
    from x5_motion import HZ, TABLE_Z, Unreachable, X5Model
    from x5_perception import _component, _foreground, propose_grasps


CAMERA = (0., -.41, 1.308)
RPY = (30., 0., 0.)
MAX_OPEN = .088


def _vector(value, n, name):
    data = np.asarray(value)
    if data.shape != (n,) or data.dtype.kind not in "iuf" or not np.isfinite(data).all():
        raise ValueError(f"Expected {n} finite numbers for {name}")
    return data.astype(float)


def _intrinsics(width, height, K):
    if K is None:
        f = 640*10/22.212
        return np.array([[f*width/640, 0., width/2], [0., f*height/480, height/2], [0., 0., 1.]])
    K = np.asarray(K, dtype=float)
    if (K.shape != (3, 3) or not np.isfinite(K).all() or
            not np.allclose(K[2], [0., 0., 1.]) or min(K[0, 0], K[1, 1]) <= 0 or
            abs(np.linalg.det(K)) < 1e-8):
        raise ValueError("Expected a calibrated 3x3 pinhole K in input pixels")
    return K


def head_projector(K, camera_xyz=CAMERA, camera_rpy_deg=RPY):
    """Return project(u,v,z) for undistorted pixels and absolute world height.

    USD uses optical forward -Z, image up +Y. The rotation describes camera
    local axes in the world frame, with extrinsic XYZ angles in degrees.
    """
    camera = _vector(camera_xyz, 3, "camera_xyz")
    angles = _vector(camera_rpy_deg, 3, "camera_rpy_deg")
    R = Rotation.from_euler("xyz", angles, degrees=True).as_matrix()
    rays = R @ np.diag([1., -1., -1.]) @ np.linalg.inv(_intrinsics(640, 480, K))

    def project(u, v, z):
        ray = rays @ [u, v, 1.]
        if ray[2] >= -1e-6 or z >= camera[2]:
            raise ValueError("Camera ray does not intersect the requested plane in front of the camera")
        return camera[:2] + (z-camera[2]) / ray[2] * ray[:2]

    return project


def _bounds(box, w, h):
    b = _vector(box, 4, "xyxy box")
    if np.any(b[2:] <= b[:2]):
        raise ValueError("Expected positive xyxy box extent in pixels")
    a = np.floor(np.clip(b[:2], 0, [w, h]))
    b = np.ceil(np.clip(b[2:], 0, [w, h]))
    return tuple(map(int, np.r_[a, b]))


def _near_point(mask, x, y):
    """Distance to foreground, allowing a point inside a hollow object's outline."""
    contours = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
    return max(0., -max(cv2.pointPolygonTest(c, (float(x), float(y)), True) for c in contours))


def _point_instance(rgb, point, project, table_z, bounds, *, level=None):
    """Find a supported component near the point against a locally smooth table."""
    h, w = rgb.shape[:2]
    u, v = point
    origin = project(u, v, table_z)
    metres = np.array([np.linalg.norm(project(u+1, v, table_z)-origin),
                       np.linalg.norm(project(u, v+1, table_z)-origin)])
    rx, ry = np.clip(.155/metres, 32, 150)
    x0, y0, x1, y1 = _bounds((u-rx, v-ry, u+rx, v+ry), w, h)
    roi = rgb[y0:y1, x0:x1]
    lab = cv2.cvtColor(cv2.GaussianBlur(roi.astype(np.float32)/255., (0, 0), .85),
                       cv2.COLOR_RGB2LAB)
    yy, xx = np.indices(roi.shape[:2], dtype=np.float32)
    dx, dy = (xx+x0-u)/rx, (yy+y0-v)/ry
    annulus = (dx*dx + dy*dy) > .55**2
    if annulus.sum() < 80:
        return None
    # Ignore distractors when fitting the background illumination gradient.
    features = np.stack((dx, dy, np.ones_like(dx)), axis=-1)
    samples = lab[annulus]
    design = features[annulus]
    err = np.linalg.norm(samples - np.median(samples, axis=0), axis=1)
    for _ in range(3):
        keep = err <= np.percentile(err, 68)+.15
        fit = np.linalg.lstsq(design[keep], samples[keep], rcond=None)[0]
        err = np.linalg.norm(samples - design @ fit, axis=1)
    delta = np.linalg.norm(lab - features @ fit, axis=2)
    floor = max(1.7, 3.*np.median(err))
    signal = np.percentile(delta[~annulus], 97)
    if signal <= floor:
        return None
    best, result = -1., None
    for cutoff in ((max(floor, .34*signal), floor) if level is None else (max(floor,level*signal),)):
        binary = cv2.morphologyEx((delta > cutoff).astype(np.uint8), cv2.MORPH_CLOSE,
                                  cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3)))
        n, labels, stats, _ = cv2.connectedComponentsWithStats(binary)
        for i in range(1, n):
            x, y, width, height, area = map(int, stats[i])
            if (area < 20 or min(width, height) < 4 or width > 1.68*rx or height > 1.68*ry
                    or x == 0 or y == 0 or x+width == x1-x0 or y+height == y1-y0):
                continue
            if not x-5 <= u-x0 < x+width+5 or not y-5 <= v-y0 < y+height+5:
                continue
            component = (labels == i).astype(np.uint8)
            distance = _near_point(component, u-x0, v-y0)
            if distance > 4.:
                continue
            if bounds is not None:
                a, b, c, d = bounds
                overlap = component[max(0,b-y0):max(0,d-y0), max(0,a-x0):max(0,c-x0)].sum()
                if overlap < .6*area or area < .04*(c-a)*(d-b):
                    continue
            centre_error = hypot((x+width/2+x0-u)/width, (y+height/2+y0-v)/height)
            contrast = np.median(delta[component > 0])/floor
            score = (.45 + .32*np.exp(-centre_error**2) + .23*min(contrast/6, 1.))*np.exp(-distance/7)
            if score > best:
                best = score
                rect = (x+x0, y+y0, x+x0+width, y+y0+height)
                result = rect, component[y:y+height, x:x+width], float(.88*score), "point"
    return result


def _segment(rgb, bounds, point, mask, project, table_z):
    if mask is not None:
        data = np.asarray(mask)
        if bounds is None:
            if data.shape != rgb.shape[:2]:
                raise ValueError("A point-only mask must have the same dimensions as RGB")
            x, y, width, height = cv2.boundingRect((data >= .5).astype(np.uint8))
            if not width or not height:
                return None
            bounds = x, y, x+width, y+height
        x, y, x1, y1 = bounds
        if data.shape == rgb.shape[:2]:
            data = data[y:y1, x:x1]
        if (data.shape != (y1-y, x1-x) or data.dtype.kind not in "buif"
                or not np.isfinite(data).all()):
            raise ValueError("Expected a binary mask matching the frame or cropped box")
        obj, _ = _component(data >= .5, data.shape, trusted=True)
        if obj is None or (point is not None and _near_point(obj, point[0]-x, point[1]-y) > 4):
            return None
        return bounds, obj, 1., "mask"
    if bounds is not None:
        obj, confidence, source = _foreground(rgb, bounds)
        if confidence < .65:
            coarse = _foreground(rgb, bounds, coarse=True)
            if coarse[1] > confidence:
                obj, confidence, source = coarse
        if obj is not None and (point is None or
                _near_point(obj, point[0]-bounds[0], point[1]-bounds[1]) <= 4):
            return bounds, obj, confidence, source
        if point is None:
            point = (np.asarray(bounds[:2])+bounds[2:])/2
    return _point_instance(rgb, point, project, table_z, bounds)


def _heights(obj, rect, project, camera, table_z):
    """A size prior, weakly updated by radial elongation in the tabletop view.

    A tall compact item projects beyond its footprint away from the camera.
    A flat elongated item can do the same, so bound that cue and keep the TCP
    low. Surface-plane height and finger centre height serve different roles.
    """
    yy, xx = np.nonzero(obj)
    points = np.stack((xx+rect[0], yy+rect[1]), axis=1)
    corners = cv2.convexHull(points.astype(np.float32)).reshape(-1, 2)
    xy = np.array([project(u, v, table_z) for u, v in corners])
    radial = xy.mean(axis=0)-camera[:2]
    distance = np.linalg.norm(radial)
    radial /= max(distance, 1e-6)
    along, across = np.ptp(xy @ np.column_stack((radial, [-radial[1], radial[0]])), axis=0)
    minor = min(cv2.minAreaRect(xy.astype(np.float32))[1])
    base = np.clip(.70*minor, .018, .062)
    excess = max(0., along-across)
    cue = (camera[2]-table_z)*excess / max(distance+excess, .12)
    weight = min(.55, excess/max(.03, across)) * min(1., distance/.20)
    estimate = float((1-weight)*base + weight*np.clip(cue, base, .12))
    # Projected vertical edges in world XY radiate from the camera's ground
    # point. For one vertical edge, 1 - near_radius/far_radius is h/camera_height.
    # Trust only a matching pair on opposite silhouette boundaries. This helps
    # distinguish tall compact objects from long flat objects lying on the table.
    hull = cv2.approxPolyDP(corners, 1.5, True).reshape(-1, 2)
    edge_height = None
    H = camera[2]-table_z
    if len(hull) >= 6 and distance > .1:
        p = np.array([project(u, v, table_z) for u, v in hull]) - camera[:2]
        following = np.roll(p, -1, axis=0)
        edge, mid = following-p, (p+following)/2
        radii = np.linalg.norm(p, axis=1)
        other = np.roll(radii, -1)
        candidate = H * np.abs(radii-other) / np.maximum(radii, other)
        length = np.linalg.norm(edge, axis=1)
        aligned = np.abs(np.sum(edge*mid, axis=1)) / np.maximum(1e-8, length*np.linalg.norm(mid, axis=1))
        offset = mid @ [-radial[1], radial[0]]
        i, j = np.argmin(offset), np.argmax(offset)
        a, b = candidate[i], candidate[j]
        if (min(aligned[i], aligned[j]) > cos(pi/24) and min(length[i], length[j]) > .008
                and .012 < min(a, b) <= max(a, b) < .15 and abs(a-b) < .007+.16*min(a, b)):
            edge_height = float((a+b)/2)
            estimate = .12*estimate + .88*edge_height
    plane = float(np.clip(H*estimate/(2*H-estimate), .009, .075))
    grasp = float(np.clip(.46*estimate, .016, .032))
    return estimate, plane, grasp, edge_height


def _contact_core(obj, rect, project, table_z, plane, estimate, edge_pair):
    """Discount visible side walls when estimating the width of a solid item.

    A standing object's silhouette includes its front, so the entire outline
    mapped to one plane can substantially overestimate width along the viewing
    direction. Intersect two projections bracketing the centre plane. Preserve
    the original outline on hollow, thin and highly concave items.
    """
    contours, hierarchy = cv2.findContours(obj, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE)
    if hierarchy is None or len(contours) != 1:
        return obj
    area = cv2.contourArea(contours[0])
    if area < .83*cv2.contourArea(cv2.convexHull(contours[0])):
        return obj
    h, w = obj.shape
    pixels = np.array([[0, 0], [w-1, 0], [w-1, h-1], [0, h-1]], np.float32)
    def mapping(height):
        xy = [project(u+rect[0], v+rect[1], table_z+height) for u, v in pixels]
        return cv2.getPerspectiveTransform(pixels, np.asarray(xy, np.float32))
    inverse = np.linalg.inv(mapping(plane))
    core = obj.copy()
    half_span = (.46 if edge_pair else .38)*estimate
    for z in (plane-half_span, plane+half_span):
        core &= cv2.warpPerspective(obj, inverse @ mapping(z), (w, h), flags=cv2.INTER_NEAREST)
    if core.sum() < (.30 if edge_pair else .42)*obj.sum() or min(cv2.boundingRect(core)[2:]) < 5:
        return obj
    return core


def _ranked(grasps, project, table_z, plane, height_uncertainty, models):
    """Prefer grasps with room for an error in the image projection plane."""
    ranked = []
    for g in grasps:
        alternative = project(g["u"], g["v"], table_z+plane-height_uncertainty)
        offset = alternative - [g["x"], g["y"]]
        lateral = abs(float(offset @ [cos(g["yaw"]), sin(g["yaw"])]))
        reserve = (MAX_OPEN-g["width"])/2
        risk = min(1., lateral/max(reserve, .001))
        g["plane_shift_m"] = float(np.linalg.norm(offset))
        g["opening_margin_m"] = float(reserve-lateral)
        for side, model in models.items():
            reach = np.linalg.norm(model.base_xyz[:2]-[g["x"], g["y"]])
            upper = g["score"] - .085*risk - .16*max(0., reach-.22)
            ranked.append((float(upper), side, g))
    return sorted(ranked, key=lambda c: -c[0])


def _check_path(model, path, passive_pose, table_z):
    """Conservative fingertip envelope and passive tool proximity checks.

    These are geometric rejection tests, not link or scene collision checks.
    """
    poses = np.stack([model.fk(step.q) for step in path])
    tips = poses[:, :3, 3]
    # Approximate pad overhang forward of the TCP, half-width and jaw offset.
    low = (tips[:, 2] - .011*np.maximum(0., -poses[:, 2, 0])
           - .009*np.abs(poses[:, 2, 2]) - .054*np.abs(poses[:, 2, 1]))
    clearance = float(low.min()-table_z)
    if clearance < .001:
        raise Unreachable("estimated fingertip envelope crosses the table")
    samples = np.linspace(0, model.tcp, 6)
    active = tips[:, None, :] - poses[:, None, :3, 0]*samples[None, :, None]
    passive = passive_pose[:3, 3] - passive_pose[:3, 0]*samples[:, None]
    separation = float(np.linalg.norm(active[:, :, None]-passive, axis=-1).min())
    if separation < .115:
        raise Unreachable("active and passive tools are too close")
    tilt = acos(float(np.clip(-poses[-1, 2, 0], -1., 1.)))
    return clearance, separation, tilt


def build_plan(rgb, q, box, urdf, *, point=None, K=None, camera_xyz=CAMERA, camera_rpy_deg=RPY,
               table_z=TABLE_Z, grasp_height=None, projection_height=None, mask=None,
               max_steps=200, tcp=.145, grip_close=None, anchor=False, slender=False):
    """Return (25 Hz targets of shape [T,14], JSON-safe diagnostics).

    Pass a pixel xyxy box or box=None and a pixel (u,v) defining the object.
    q is [left 6 radians, normalized opening, right 6 radians, opening].
    Heights are in metres above the table. K must match the input resolution.
    An empty path means no admissible plan. Invalid inputs raise ValueError.
    A caller can inspect a test lift after executing path[:info["probe_end"]].
    The second part of the path assumes the test succeeded.
    """
    if not isinstance(rgb, np.ndarray) or rgb.dtype != np.uint8 or rgb.ndim != 3 or rgb.shape[2] != 3:
        raise ValueError("Expected HWC uint8 RGB")
    h, w = rgb.shape[:2]
    if min(h, w) < 16 or (box is None and point is None):
        raise ValueError("A valid image and at least one grounded point or detection are required")
    if type(max_steps) is not int or max_steps < 1:
        raise ValueError("max_steps must be a positive integer")
    if not np.isfinite([table_z, tcp]).all() or tcp <= 0:
        raise ValueError("Invalid table or TCP height")
    if grip_close is not None and not 0 <= grip_close <= 1:
        raise ValueError("Expected a normalized gripper command")
    for name, value in (("grasp_height", grasp_height), ("projection_height", projection_height)):
        if value is not None and not (np.isfinite(value) and value >= 0):
            raise ValueError(f"Invalid {name}")
    q = _vector(q, 14, "dual-arm state")
    if np.any((q[[6, 13]] < -.001) | (q[[6, 13]] > 1.001)):
        raise ValueError("Expected normalized opening commands")
    q[[6, 13]] = np.clip(q[[6, 13]], 0., 1.)
    uv = None if point is None else _vector(point, 2, "pixel point")
    bounds = None if box is None else _bounds(box, w, h)
    intrinsics = _intrinsics(w, h, K)
    camera = _vector(camera_xyz, 3, "camera_xyz")
    project = head_projector(intrinsics, camera, camera_rpy_deg)
    info = dict(ok=False, reason="", box=None, point=None if uv is None else uv.tolist(),
                K=intrinsics.tolist(), camera_xyz=camera.tolist(),
                camera_rpy_deg=np.asarray(camera_rpy_deg, float).tolist(), table_z=float(table_z),
                tcp=float(tcp), hz=HZ, phases=[], probe_end=0, candidates=[], rejected={})

    def fail(reason):
        info["reason"] = reason
        return np.empty((0, 14), float), info

    if uv is not None and not (0 <= uv[0] < w and 0 <= uv[1] < h):
        return fail("point_outside_image")
    if bounds is not None:
        x0, y0, x1, y1 = bounds
        if min(x1-x0, y1-y0) < 5:
            return fail("box_too_small")
        if uv is not None and not (x0-4 <= uv[0] < x1+4 and y0-4 <= uv[1] < y1+4):
            return fail("point_box_mismatch")
    result = _segment(rgb, bounds, uv, mask, project, table_z)
    if result is None:
        return fail("no_supported_foreground")
    rect, obj, confidence, source = result
    info.update(box=list(rect), source=source, foreground_score=float(confidence),
                foreground_pixels=int(np.count_nonzero(obj)))
    estimate, plane, grasp, edges = _heights(obj, rect, project, camera, table_z)
    if slender and anchor and uv is not None and edges is None:
        from x5_anchor import anchored
        proposal,_=anchored(rgb,uv,project,table_z,plane,grasp,MAX_OPEN)
        if proposal:
            # Thin-object prior, only when vertical edges provide no direct cue.
            estimate=float(np.clip(.45*proposal[0]["width"],.025,.043))
            plane=.5*estimate
            grasp=float(np.clip(.5*estimate,.0165,.0215))
            info["thin_prior"]=True
    plane = plane if projection_height is None else float(projection_height)
    grasp = grasp if grasp_height is None else float(grasp_height)
    uncertainty = float(np.clip((.18 if edges else .4)*plane, .005, .018))
    info.update(estimated_object_height_m=estimate, edge_height_m=edges, projection_height_m=plane,
                grasp_height_m=grasp, plane_sensitivity_m=uncertainty)
    if grasp < .012:
        return fail("insufficient_fingertip_clearance")
    core = obj if projection_height is not None else _contact_core(
        obj, rect, project, table_z, plane, estimate, edges is not None)
    info["core_fraction"] = float(core.sum()/obj.sum())
    grasps = propose_grasps(rgb, rect, project, core, table_z=table_z, grasp_height=grasp,
                            projection_height=plane, max_width=MAX_OPEN, top_k=16)
    for g in grasps:
        g.update(source=source, score=float(g["score"]*confidence))
    if anchor and uv is not None:
        from x5_anchor import anchored
        primary,diagnostics=anchored(rgb,uv,project,table_z,plane,grasp,MAX_OPEN)
        info["short_axis"]=diagnostics
        center=project(*uv,table_z+plane)
        nearby=[g for g in grasps if np.linalg.norm(center-[g["x"],g["y"]])<=.015]
        info["remote_rejections"]=len(grasps)-len(nearby)
        if slender and bounds is not None:
            if not primary:return fail("short_axis_not_confirmed")
            grasps=primary
        else:
            grasps=primary+nearby
    info["candidates"] = grasps
    if not grasps:
        return fail("no_opposing_contacts")

    # Read the same URDF once for both arms, without advancing a caller's stream.
    xml = urdf.getvalue() if hasattr(urdf, "getvalue") else Path(urdf).read_bytes()
    if isinstance(xml, str):
        xml = xml.encode("utf-8")
    models, states, starts = {}, {}, {}
    for side, state in zip(("left", "right"), q.reshape(2, 7)):
        model = X5Model(BytesIO(xml), side, tcp=tcp)
        bounded = np.clip(state[:6], model.lower, model.upper)
        if np.max(np.abs(state[:6]-bounded)) > .002:
            return fail("initial_joint_limit")
        models[side], states[side] = model, (bounded, float(state[6]))
        starts[side] = model.fk(bounded)

    best = None
    for upper, arm, g in _ranked(grasps, project, table_z, plane, uncertainty, models):
        if best and upper <= best[0]:
            break
        passive = "right" if arm == "left" else "left"
        active_q, opening = states[arm]
        # Reserve compression for contour overestimation and compliant contact.
        close = float(np.clip(.58*g["width"]-.004, 0., .032)/MAX_OPEN)
        if grip_close is not None:
            close = float(grip_close)
        try:
            path = models[arm].plan(active_q, g["x"], g["y"], g["z"], g["yaw"],
                                    grip_start=opening, grip_close=close, lift=.15, probe=.03,
                                    clearance=max(.105, estimate+.025))
            if len(path) > max_steps:
                raise Unreachable("step budget")
            clearance, separation, tilt = _check_path(models[arm], path, starts[passive], table_z)
        except Unreachable as exc:
            reason = str(exc)
            info["rejected"][reason] = info["rejected"].get(reason, 0) + 1
            continue
        rank = upper - .13*tilt - .025*len(path)/max_steps
        if best is None or rank > best[0]:
            best = rank, arm, g, path, states[passive], close, clearance, separation, tilt

    if best is None:
        return fail("no_admissible_path")
    rank, arm, grasp, path, other, close, clearance, separation, tilt = best
    targets = np.stack([step.vector(*other) for step in path])
    phases = [step.phase for step in path]
    info.update(ok=True, arm=arm, grasp=grasp, rank=float(rank), phases=phases,
                probe_end=phases.index("lift"), steps=len(path), grip_close=float(close),
                estimated_tip_clearance_m=clearance, tool_separation_m=separation, tilt_rad=tilt)
    return targets, info
