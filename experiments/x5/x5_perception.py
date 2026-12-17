"""Single-view grasp proposals from an already identified 2-D object.

No simulator, task data, detector, or robot dependencies. The callback
project(u, v, z) intersects the camera ray with a horizontal plane and returns
world (x, y) in metres. Pixel coordinates refer to RGB pixel centres.

Monocular RGB cannot determine grasp height or true contact geometry. These
are planar hypotheses. The scores rank image evidence and opposite-pad support,
not measured success probabilities. Check IK and scene clearance separately.
"""

from math import atan2, ceil, cos, hypot, pi, sin

import cv2
import numpy as np


def _component(binary, shape, *, trusted=False):
    """Pick one box-consistent connected component and preserve interior holes."""
    h, w = shape
    count, labels, stats, centers = cv2.connectedComponentsWithStats(binary.astype(np.uint8))
    if count < 2:
        return None, 0.
    extents = stats[1:, 2:4] / [w, h]
    areas = stats[1:, 4]
    offset = np.linalg.norm((centers[1:] + .5) / [w, h] - .5, axis=1)
    fits = .55 * np.sqrt(extents.prod(axis=1)) + .45 * np.exp(-4 * offset**2)
    valid = (areas >= max(12, .015*w*h)) & (extents.min(axis=1) >= (.06 if trusted else .25))
    if not valid.any():
        return None, 0.
    index = np.argmax(np.where(valid, fits * np.sqrt(areas), -1.))
    return (labels == index + 1).astype(np.uint8), float(fits[index])


def _foreground(rgb, bounds, *, coarse=False):
    """Fit background colour and texture statistics outside the detection."""
    x0, y0, x1, y1 = bounds
    h, w = y1-y0, x1-x0
    pad = max(8, round(.28*min(w, h)))
    x, y = max(x0-pad, 0), max(y0-pad, 0)
    roi = rgb[y:y1+pad, x:x1+pad]
    sy, sx = slice(y0-y, y1-y), slice(x0-x, x1-x)
    outside = np.ones(roi.shape[:2], np.uint8)
    outside[sy, sx] = 0
    ring = cv2.erode(outside, np.ones((5, 5), np.uint8)).astype(bool)
    if ring.sum() < 60:
        return None, 0., "background"

    # Fit a sloping table rather than a single background swatch. Trim
    # outliers so a neighbouring object in the ring does not drive the fit.
    sigma = float(np.clip(min(w, h)/15, 1.8, 5.)) if coarse else float(np.clip(min(w, h)/65, .8, 2.2))
    smooth = cv2.GaussianBlur(roi.astype(np.float32)/255., (0, 0), sigma)
    lab = cv2.cvtColor(smooth, cv2.COLOR_RGB2LAB)
    yy, xx = np.indices(ring.shape, dtype=np.float32)
    design = np.stack((xx/w, yy/h, np.ones_like(xx)), axis=-1)
    stride = max(1, int(np.ceil(ring.sum()/5000)))
    X, values = design[ring][::stride], lab[ring][::stride]
    keep = np.ones(len(X), bool)
    for _ in range(3):
        fit = np.linalg.lstsq(X[keep], values[keep], rcond=None)[0]
        err = np.linalg.norm(values - X @ fit, axis=1)
        keep = err <= np.percentile(err, 80) + .1
    residual = lab - design @ fit
    noise = np.maximum(np.median(np.abs(residual[ring]), axis=0)*1.4826, [.32, .5, .5])
    distance = np.linalg.norm(residual / noise, axis=2)
    floor = max(3.4, float(np.percentile(distance[ring], 86)) * 1.35)
    inside = distance[sy, sx]
    high = np.percentile(inside, 95)
    if high <= floor:
        return None, 0., "background"

    # A soft threshold keeps low-contrast features. The stricter hypothesis
    # separates an opaque foreground from an attached, low-contrast shadow.
    scaled = np.clip(inside*255/high, 0, 255).astype(np.uint8)
    otsu = cv2.threshold(scaled, 0, 255, cv2.THRESH_BINARY | cv2.THRESH_OTSU)[0]
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
    grad = np.maximum.reduce([
        cv2.magnitude(cv2.Sobel(ch, cv2.CV_32F, 1, 0), cv2.Sobel(ch, cv2.CV_32F, 0, 1))
        for ch in cv2.split(lab)
    ])
    grad_floor = max(float(np.percentile(grad[ring], 85))*1.5, .85 if coarse else 1.8)
    edges = (grad > grad_floor).astype(np.uint8)
    hypotheses = []
    for cutoff in (max(floor, otsu * high / 255.), floor):
        binary = cv2.morphologyEx((inside > cutoff).astype(np.uint8), cv2.MORPH_CLOSE, kernel)
        hypotheses.append((binary, "background"))

    # Use a closed contour only as a fallback. Filled silhouettes alone
    # cannot establish whether an inner region is empty.
    contours, _ = cv2.findContours(cv2.morphologyEx(edges, cv2.MORPH_CLOSE, kernel),
                                   cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    outline = np.zeros_like(edges)
    cv2.drawContours(outline, [c for c in contours if cv2.contourArea(c) > .04*w*h],
                     -1, 1, cv2.FILLED)
    hypotheses.append((outline[sy, sx], "contour"))

    best = None, 0., "background"
    for index, (binary, source) in enumerate(hypotheses):
        obj, fit = _component(binary, (h, w))
        if obj is None:
            continue
        # Score contours against gradients in the uncropped image, including
        # the detection boundary. Reject texture blobs and invented box edges.
        full = np.zeros_like(edges)
        full[sy, sx] = obj
        band = cv2.morphologyEx(full, cv2.MORPH_GRADIENT, kernel).astype(bool)
        support = float(np.mean(edges[band])) if band.any() else 0.
        contrast = float(np.median(inside[obj > 0])) / floor
        if support < .16 or contrast < 1.06:
            continue
        quality = .39*fit + .34*support + .27*(1 - np.exp(-contrast/2.5))
        quality *= (.95, .90, .68)[index] * (.86 if coarse else 1.)
        if quality > best[1]:
            best = obj, float(quality), source
    return best


def _rectify(obj, project, x0, y0, z):
    """Fit a pixel-to-world homography locally, then rectify to a metric grid."""
    h, w = obj.shape
    pixels = np.array([(u, v) for v in (0., (h-1)/2, h-1.) for u in (0., (w-1)/2, w-1.)])
    xy = np.asarray([project(float(u+x0), float(v+y0), z) for u, v in pixels], dtype=float)
    if xy.shape != (9, 2) or not np.isfinite(xy).all():
        raise ValueError("project(u,v,z) must return finite (x,y) metres")
    origin = xy[4]
    delta = xy - origin
    H, _ = cv2.findHomography(pixels, delta, 0)
    if H is None or not np.isfinite(H).all() or abs(np.linalg.det(H)) < 1e-14:
        raise ValueError("Degenerate camera projection")
    reprojection = cv2.perspectiveTransform(pixels[None], H)[0]
    if np.max(np.linalg.norm(reprojection - delta, axis=1)) > .002:
        raise ValueError("Projection residual exceeds 2 mm. Undistort the input first.")
    radius = float(np.linalg.norm(delta, axis=1).max())
    scale = max(.00065, radius/155.)
    mid = ceil(radius/scale) + 4
    side = 2*mid + 1
    to_grid = np.array([[1/scale, 0., mid], [0., 1/scale, mid], [0., 0., 1.]]) @ H
    image = cv2.warpPerspective(obj.astype(np.float32), to_grid, (side, side))
    return (image >= .5).astype(np.uint8), origin, np.linalg.inv(H), scale, mid


def _contacts(mask, pad, tolerance, width_limit, finger, margin):
    """Opposing pad contacts along the horizontal axis of a rotated mask.

    Check outer contacts spanning a hole and separate walls where a fully
    open finger can actually descend into the gap. All units here are cells.
    """
    span = cv2.dilate(mask, np.ones((2*pad+1, 1), np.uint8))
    transitions = np.diff(np.pad(span.astype(np.int8), ((0, 0), (1, 1))), axis=1)
    rows, left = np.nonzero(transitions == 1)
    right = np.nonzero(transitions == -1)[1] - 1
    if not len(rows):
        return None
    first = np.r_[True, rows[1:] != rows[:-1]]
    last = np.r_[rows[:-1] != rows[1:], True]
    # Require clearance for both fingers from descent at full opening to close.
    center = (left+right)/2
    space = width_limit/2 + finger + margin
    clear = (first | (center - np.roll(right, 1) > space)) & (last | (np.roll(left, -1) - center > space))
    # For a split cross section, also evaluate both outer surfaces as one grasp.
    multi = first & ~last
    rows, left, right = (np.r_[rows[clear], rows[multi]], np.r_[left[clear], left[multi]],
                         np.r_[right[clear], right[last & ~first]])
    width = right-left+1
    take = (width >= max(3, 2*tolerance)) & (width <= width_limit-2*margin)
    if not take.any():
        return None
    rows, left, right = rows[take], left[take], right[take]
    h, w = mask.shape
    strip = np.clip(rows[:, None, None] + np.arange(-pad, pad+1)[None, :, None], 0, h-1)
    offsets = np.arange(tolerance)[None, None, :]
    def side(edge, sign):
        cols = np.clip(edge[:, None, None] + sign*offsets, 0, w-1)
        return mask[strip, cols].any(axis=2)
    a, b = side(left, 1), side(right, -1)
    support = .5 * np.minimum(a.mean(axis=1), b.mean(axis=1)) + .5 * (a & b).mean(axis=1)
    return (left+right)/2, rows, right-left+1, support


def _search(grid, mid, scale, max_width, pad_length, finger_thickness, clearance):
    yy, xx = np.nonzero(grid)
    if len(xx) < 12:
        return []
    centroid = np.array([xx.mean()-mid, yy.mean()-mid])
    # A modest centre prior reduces torque without forcing contacts at a
    # concavity, thin appendage or the centre of an asymmetric detection box.
    radius = max(.014/scale, np.sqrt(len(xx)/np.pi)*.75)
    axis = np.linalg.eigh(np.cov([xx, yy]))[1][:, 0]
    angles = list(np.arange(36) * pi/36) + [atan2(axis[1], axis[0]) % pi]
    pad = max(1, round(pad_length/(2*scale)))
    tol = max(1, round(.0025/scale))
    candidates = []
    for yaw in angles:
        c, s = cos(yaw), sin(yaw)
        rotate = np.array([[c, s, mid*(1-c-s)], [-s, c, mid*(1+s-c)]])
        view = cv2.warpAffine(grid, rotate, grid.shape[::-1], flags=cv2.INTER_NEAREST)
        contacts = _contacts(view, pad, tol, max_width/scale, finger_thickness/scale, clearance/scale)
        if contacts is None:
            continue
        u, v, width, support = contacts
        dx, dy = c*(u-mid)-s*(v-mid), s*(u-mid)+c*(v-mid)
        balance = np.exp(-.5*((dx-centroid[0])**2+(dy-centroid[1])**2)/radius**2)
        width_m = width * scale
        reserve = np.clip((max_width-width_m-2*clearance)/.015, 0., 1.)
        thickness = np.minimum(1., width_m/.018)
        score = (.48*support + .37*balance + .15*thickness) * (.75+.25*reserve)
        score *= 1. - .15*width_m/max_width
        score[support < .24] = 0.
        # Retain spatial alternatives for reachability checks and rescoring.
        for _ in range(4):
            j = int(score.argmax())
            if score[j] < .40:
                break
            candidates.append(tuple(map(float, (score[j], dx[j]*scale, dy[j]*scale, yaw,
                                                width_m[j], support[j]))))
            score[(dx-dx[j])**2 + (dy-dy[j])**2 < (.009/scale)**2] = 0.
    return sorted(candidates, key=lambda row: -row[0])


def propose_grasps(rgb, box_xyxy, project, mask=None, *, table_z=.765, grasp_height=.025,
                   projection_height=None, max_width=.088, top_k=5, pad_length=.016,
                   finger_thickness=.010, clearance=.003):
    """Rank planar grasp candidates for the object in an xyxy detection.

    rgb: HWC uint8. Box: [x0,y0,x1,y1), in original image pixels. Optional
    mask: full-frame or clipped box-sized 2-D mask, bool, 0/1, 0/255 or [0,1]
    probabilities. A supplied empty mask returns no grasp, without fallback.
    Heights are offsets above table_z. projection_height defaults to
    grasp_height and models the visible silhouette plane independently of TCP.
    Dimensions are metres. Jaw measurements are configurable approximations.

    Returns a list of dictionaries with world x,y,z, source u,v, jaw-line
    yaw in [0,pi), projected width, support fraction, score and mask source.
    Returns [] for insufficient evidence or no admissible contact pair.
    """
    if not isinstance(rgb, np.ndarray) or rgb.dtype != np.uint8 or rgb.ndim != 3 or rgb.shape[2] != 3:
        raise ValueError("Expected HWC uint8 RGB")
    h, w = rgb.shape[:2]
    box = np.asarray(box_xyxy, dtype=float)
    if box.shape != (4,) or not np.isfinite(box).all() or np.any(box[2:] <= box[:2]):
        raise ValueError("Expected finite xyxy detection with positive area")
    plane = grasp_height if projection_height is None else projection_height
    dims = [grasp_height, max_width, pad_length, finger_thickness]
    if (not np.isfinite([table_z, plane, clearance, *dims]).all() or min(dims) <= 0 or
            min(plane, clearance) < 0 or max_width <= 2*clearance or
            not isinstance(top_k, (int, np.integer)) or top_k < 1):
        raise ValueError("Invalid grasp geometry or candidate limit")
    x0, y0 = np.floor(np.clip(box[:2], 0, [w, h])).astype(int)
    x1, y1 = np.ceil(np.clip(box[2:], 0, [w, h])).astype(int)
    shape = (y1-y0, x1-x0)
    if min(shape) < 5:
        return []
    if mask is None:
        bounds = (x0, y0, x1, y1)
        obj, quality, source = _foreground(rgb, bounds)
        if quality < .65:
            coarse = _foreground(rgb, bounds, coarse=True)
            if coarse[1] > quality:
                obj, quality, source = coarse
    else:
        data = np.asarray(mask)
        if data.shape == (h, w):
            data = data[y0:y1, x0:x1]
        if data.shape != shape or data.dtype.kind not in "buif" or not np.isfinite(data).all():
            raise ValueError("Invalid 2-D mask or mask size")
        obj, quality = _component(data >= .5, shape, trusted=True)
        source = "mask"
        quality = .8 + .2*quality
    if obj is None:
        return []
    grid, origin, inverse, scale, mid = _rectify(obj, project, x0, y0, table_z+plane)
    choices = _search(grid, mid, scale, max_width, pad_length, finger_thickness, clearance)
    result = []
    for geometric, dx, dy, yaw, width, support in choices:
        x, y = map(float, origin + [dx, dy])
        if any(hypot(g["x"]-x, g["y"]-y) < .009 and abs(cos(g["yaw"]-yaw)) > .94 for g in result):
            continue
        uv = inverse @ [dx, dy, 1.]
        u, v = float(x0 + uv[0]/uv[2]), float(y0 + uv[1]/uv[2])
        result.append(dict(x=x, y=y, z=float(table_z+grasp_height), yaw=yaw, u=u, v=v,
                           width=width, support=support, score=quality*geometric, source=source))
        if len(result) == top_k:
            break
    return result
