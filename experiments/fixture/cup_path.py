'''G1 left-arm test reference for official cup-tree instance 0 exclusively.

The trajectory uses known scene geometry. The only output is joint targets.
No object pose, constraint, drive gain, collision or material is modified.
Run this file in .probe to recompute the reference and check it against USD.
'''

_ARM = tuple(f"idx{20+i}_arm_l_joint{i}" for i in range(1, 8))
_JAW = "idx41_gripper_l_outer_joint1"
_OPEN = .785
_PRELOAD = .33
# FK origin is arm_l_end_link. Local X is the jaw axis, Z the approach axis.
_OFFSET = .135
_HEIGHT = .775
_YAW = 42.
_TILT = 7.
# Seven levels from 84 mm above the grasp to the horizontal side pinch.
_LEVELS = (.084, .070, .056, .042, .028, .014, 0.)
_ROUTE = (
    (-0.5677697079, 1.0212608345, 0.1630373642, -1.2679924276, 0.6172190821, 0.9448812575, 0.7211668474),
    (-0.5984518047, 1.0478936322, 0.1675836543, -1.1754352687, 0.6186502933, 0.9972778381, 0.7618772092),
    (-0.6324588406, 1.0740035168, 0.1720065977, -1.0754468162, 0.6202251770, 1.0524793462, 0.8049551405),
    (-0.6707374085, 1.0998052281, 0.1764597086, -0.9657615172, 0.6221373811, 1.1115885729, 0.8512214715),
    (-0.7148277001, 1.1256180399, 0.1811796410, -0.8426382122, 0.6246739691, 1.1763916739, 0.9020371723),
    (-0.7676108510, 1.1520140686, 0.1866003732, -0.6990482953, 0.6283365818, 1.2502283641, 0.9599806843),
    (-0.8359118066, 1.1803370467, 0.1937688656, -0.5182903249, 0.6342808741, 1.3410251728, 1.0312147665),
)


# Alternative upper-handle pinch. Thin inner finger inside the cup and
# broad outer pad outside the loop. This is not an attachment constraint.
_HANDLE_ROUTE = (
    (-2.0256947956, 1.2264162585, 1.1613126554, -1.3161124504, 1.7197644703, 1.7068101242, -0.0160693737),
    (-1.9992412087, 1.2310371097, 1.1715361698, -1.2927531304, 1.7416006728, 1.6775899425, 0.0087021214),
    (-1.9735394058, 1.2369007476, 1.1813699323, -1.2658281194, 1.7623312269, 1.6477978204, 0.0346958717),
    (-1.9486173287, 1.2440963032, 1.1907428001, -1.2352289416, 1.7818304052, 1.6174357672, 0.0620028051),
    (-1.9245012183, 1.2527180374, 1.1995824438, -1.2008119582, 1.7999725784, 1.5865048984, 0.0907412784),
    (-1.9012189202, 1.2628767479, 1.2078121468, -1.1623863949, 1.8166346392, 1.5550053222, 0.1210721644),
    (-1.8788038736, 1.2747048835, 1.2153524765, -1.1196982783, 1.8316891227, 1.5229307083, 0.1532086487),
)
_HANDLE_RADIAL = (.634, -.773)
_HANDLE_OFFSET = .138
_HANDLE_HEIGHT = .786


def plan(mode="body"):
    'Absolute joint goals for instance 0, body or handle grasp.'
    if mode == "body":
        route, opening, preclose, preload, open_seconds = _ROUTE, _OPEN, .51, _PRELOAD, .35
    elif mode == "handle":
        route, opening, preclose, preload, open_seconds = _HANDLE_ROUTE, .34, .23, .095, .75
    else:
        raise ValueError("mode must be body or handle")

    def targets(q, jaw):
        return {**dict(zip(_ARM, q)), _JAW: jaw}

    path = [("open", open_seconds, {_JAW: opening}),
            ("approach", 1.85, targets(route[0], opening))]
    path.extend(("descend", dt, targets(q, opening))
                for dt, q in zip((.28, .28, .30, .32, .35, .43), route[1:]))
    path += [("settle", .30, targets(route[-1], opening)),
             ("preclose", .48, targets(route[-1], preclose)),
             ("close", .48, targets(route[-1], preload)),
             ("grip_settle", .32, targets(route[-1], preload))]
    path.extend(("lift", dt, targets(q, preload))
                for dt, q in zip((.50, .42, .40, .38, .36, .36), route[-2::-1]))
    path.append(("hold", 1.20, targets(route[0], preload)))
    return path


def _solve(mode="body"):
    import json
    import numpy as np
    from pxr import Usd, UsdGeom, UsdPhysics
    from scipy.optimize import least_squares
    from scipy.spatial.transform import Rotation
    from geniesim_benchmark.utils.usd_ik import UsdIKFKSolver
    import task_assets as assets

    initial = assets.initial_state()
    j = initial["joints"]
    assert abs(j[_JAW] - _OPEN) < 1e-6
    s = Usd.Stage.CreateInMemory()
    paths = assets.load_scene(s, 0, background=False)
    cup = s.GetPrimAtPath(paths["cup"])
    scene = json.loads((assets.TASK / "0/scene_info.json").read_text())["layout"]
    assert scene[cup.GetName()]["usd"] == "benchmark_cup_118"
    mesh, = (p for p in Usd.PrimRange(cup) if p.HasAPI(UsdPhysics.CollisionAPI))
    tf = np.array(UsdGeom.XformCache().GetLocalToWorldTransform(mesh)).T
    vertices = np.array(mesh.GetAttribute("points").Get()) @ tf[:3, :3].T + tf[:3, 3]
    # The handle displaces the asset origin. Use the rim ring above the handle.
    ring = vertices[vertices[:, 2] > vertices[:, 2].max() - .001, :2]
    center = (ring.max(axis=0) + ring.min(axis=0)) / 2
    assert np.max(abs(center - [-.10634, .14215])) < .0001
    assert np.max(abs(np.ptp(ring, axis=0) - .07256)) < .0001

    model = assets.ASSETS / "robot/G1_omnipicker/robot.usda"
    solver = UsdIKFKSolver("G1_omnipicker", model)
    assert tuple(solver.joint_names[:7]) == _ARM
    base = np.eye(4)
    base[:3, :3] = Rotation.from_quat(np.roll(initial["quaternion"], -1)).as_matrix()
    base[:3, 3] = initial["position"]
    root = base @ solver.base_transform(j)
    lo, hi = solver.lower[:7], solver.upper[:7]

    def fk(q):
        return root @ solver._fk("left", q)

    if mode == "handle":
        aim = center + .046*np.array(_HANDLE_RADIAL)
        height, offset = _HANDLE_HEIGHT, _HANDLE_OFFSET
        a, tilt = np.deg2rad([-50.65, 73.])
    elif mode == "body":
        aim, height, offset = center, _HEIGHT, _OFFSET
        a, tilt = np.deg2rad([_YAW, _TILT])
    else:
        raise ValueError("mode must be body or handle")
    x = np.array([-np.cos(a), -np.sin(a), 0.])
    z = np.array([np.sin(a)*np.cos(tilt), -np.cos(a)*np.cos(tilt), -np.sin(tilt)])
    rotation = np.column_stack([x, np.cross(z, x), z])
    home = np.array([j[name] for name in _ARM])
    route = []
    previous = home
    for level in _LEVELS:
        target = np.r_[aim, height + level] - offset*z

        def residual(q):
            f = fk(q)
            angle = Rotation.from_matrix(rotation.T @ f[:3, :3]).as_rotvec()
            return np.r_[f[:3, 3]-target, .17*angle, .00012*(q-previous)]

        result = least_squares(residual, previous, bounds=(lo+.018, hi-.018),
                               max_nfev=100, ftol=1e-9, gtol=1e-10)
        if not np.isfinite(result.x).all() or np.linalg.norm(result.fun[:6]) > 1.e-5:
            raise ValueError(f"left-arm reference did not converge at {level}: {result.fun[:6]}")
        route.append(result.x.copy())
        previous = result.x
    return np.array(route), fk, rotation, center, lo, hi, home, aim, height, offset


def verify(mode="body"):
    import numpy as np
    from scipy.spatial.transform import Rotation
    route, fk, rot, center, lo, hi, home, aim, height, offset = _solve(mode)
    saved = np.asarray(_ROUTE if mode == "body" else _HANDLE_ROUTE)
    assert saved.shape == (len(_LEVELS), 7)
    assert np.isfinite(saved).all() and np.all((saved >= lo) & (saved <= hi))
    assert np.max(abs(saved-route)) < .001
    assert all(0 <= target[_JAW] <= np.pi / 4 for _, _, target in plan(mode))
    err_m, err_deg, xy = [], [], []
    for i, (q, level) in enumerate(zip(saved, _LEVELS)):
        f = fk(q)
        p = f[:3, 3] + offset*f[:3, 2]
        err_m.append(np.linalg.norm(p - np.r_[aim, height+level]))
        err_deg.append(np.rad2deg(Rotation.from_matrix(rot.T @ f[:3, :3]).magnitude()))
        if i:
            for qi in np.linspace(saved[i-1], q, 21):
                h = fk(qi)
                xy.append(np.linalg.norm(h[:2, 3] + offset*h[:2, 2] - aim))
    assert max(err_m) < 2.e-5 and max(err_deg) < .01
    assert max(xy) < .001
    waypoint = home
    peak = 0.
    for _, seconds, target in plan(mode):
        q = np.array([target.get(n, waypoint[i]) for i, n in enumerate(_ARM)])
        peak = max(peak, float(np.max(abs(q-waypoint))*np.pi/(2.*seconds)))
        waypoint = q
    return dict(mode=mode, aim_xy_m=aim.tolist(), levels=len(saved), phases=len(plan(mode)), duration_s=sum(t for _,t,_ in plan(mode)),
                cup_center_xy_m=center.tolist(), peak_arm_rad_s=peak,
                max_position_mm=float(max(err_m)*1000), max_orientation_deg=float(max(err_deg)),
                max_descent_xy_mm=float(max(xy)*1000),
                min_arm_limit_margin_rad=float(np.minimum(saved-lo, hi-saved).min()),
                requested_lift_mm=84., verified_object_lift=False)


if __name__ == "__main__":
    import json
    print(json.dumps([verify("body"), verify("handle")], sort_keys=True))
