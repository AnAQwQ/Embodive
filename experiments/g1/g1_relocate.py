"""Recover a single upright block's table position from the clean G1 RGB view.

Only for Scene.render(clean=True) after the arms are home and the block has
settled. The known top-plane height does not hold for tipped or stacked blocks.
No reference image, simulator pose or previous pick position is used.
"""
import numpy as np
from PIL import Image

if __package__:
    from .g1_movie import view_matrix
    from .g1_offset import SWATCHES
else:
    from g1_movie import view_matrix
    from g1_offset import SWATCHES


# Scene.input_camera, after the 1280 x 720 -> 960 x 540 resize. The table
# centre is (-.15, 0, .734-.024). The top of a resting block is .734+.066.
WIDTH, HEIGHT = 960, 540
TARGET = np.array([-.005, 0., .765])
EYE = TARGET + [-.001, 0., 1.35]
VIEW = view_matrix(EYE, TARGET)[:3, :3]
FOCAL = WIDTH * 1.35 / 1.10
TOP, SIDE = .800, .046


def _xy(u, v):
    """Intersect rays through pixel centres with the top plane, in metres."""
    # The OpenGL frame is flipped before Pillow resizes it. In camera space
    # the forward direction is -Z. In world space image right is -Y, up is +X.
    rays = np.column_stack(((u + .5 - WIDTH/2) / FOCAL,
                            (HEIGHT/2 - v - .5) / FOCAL, -np.ones_like(u)))
    rays = rays @ VIEW
    return EYE[:2] + rays[:, :2] * ((TOP - EYE[2]) / rays[:, 2:3])


def _check_square(mask, u, v, points, centre):
    # A square has no unique PCA axis. Its fourth complex moment rotates by
    # four times the face angle, and is negative for an axis-aligned square.
    dx, dy = (points - centre).T
    z = dx + 1j*dy
    rotate = np.exp(-.25j * np.angle(-np.mean(z**4)))
    aligned = z * rotate
    radii = np.maximum(abs(aligned.real), abs(aligned.imag))
    if radii.max() > SIDE/2 + .0015:
        raise ValueError("Unexpected contour or separated colour patches")

    # Check the *inside* too. A split face or hole can have the same centroid
    # as an intact block. Ignore two pixels at the JPEG/antialiasing boundary.
    cols = np.arange(u.min()-4, u.max()+5)
    rows = np.arange(v.min()-4, v.max()+5)
    uu, vv = np.meshgrid(cols, rows)
    dx, dy = (_xy(uu.ravel(), vv.ravel()) - centre).T
    local = (dx + 1j*dy) * rotate
    inner = np.maximum(abs(local.real), abs(local.imag)) < SIDE/2 - .0025
    if not inner.any() or np.count_nonzero(~mask[vv.ravel()[inner], uu.ravel()[inner]]) > 4:
        raise ValueError("Occluded or fragmented top face")


def locate(image, key):
    """Return [world x, world y] in metres or raise ValueError to skip the retry.

    image must be the original 960 x 540 PIL RGB view. key is a physical ID
    ('1'..'4'), not the left-to-right index in a cloud reply.
    """
    if not isinstance(key, str) or key not in SWATCHES:
        raise ValueError("Unknown block ID")
    if not isinstance(image, Image.Image) or image.mode != "RGB" or image.size != (WIDTH, HEIGHT):
        raise ValueError("Expected the calibrated 960 x 540 RGB frame")
    delta = np.asarray(image, dtype=np.float32) - np.asarray(SWATCHES[key], dtype=np.float32)
    mask = np.einsum("ijk,ijk->ij", delta, delta) < 28**2
    v, u = np.nonzero(mask)
    # Gate the whole frame before applying the pick zone. In particular, do
    # not silently choose one of two same-colour objects in different zones.
    side_px = SIDE * FOCAL / (EYE[2] - TOP)
    if not .89 * side_px**2 <= len(u) <= 1.09 * side_px**2:
        raise ValueError("Missing, duplicate or incomplete top face")
    if (np.ptp(u) > 61 or np.ptp(v) > 61 or u.min() < 4 or v.min() < 4
            or u.max() >= WIDTH-4 or v.max() >= HEIGHT-4):
        raise ValueError("Clipped or ambiguous top face")
    points = _xy(u, v)
    centre = points.mean(axis=0)
    x, y = centre
    side = 1 if key in ("2", "3") else -1
    # The original side bands start outside the central baskets. The deck
    # extends to |y|=.445. Keep the whole face on the table, allowing 1 pixel.
    if (abs(x) > .125 or not .240 <= side*y <= .422
            or np.max(abs(points[:, 1])) > .446):
        raise ValueError("Outside the assigned pickup band")
    _check_square(mask, u, v, points, centre)
    return [float(x), float(y)]
