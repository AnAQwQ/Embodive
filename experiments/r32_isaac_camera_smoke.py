"""Single official Genie Sim RGB-D render smoke.

It binds one real render product and the official camera calibration helper to
the Embodive SensorFrame boundary. No detection is inferred from simulator
poses, and the script does not execute a robot action.
"""
from __future__ import annotations
import json, sys
import hashlib
import traceback
import types
try:
    import colorama  # type: ignore
except ModuleNotFoundError:
    class _Color:
        def __getattr__(self, _name): return ''
    colorama=types.ModuleType('colorama')
    colorama.Fore=_Color(); colorama.Style=_Color(); colorama.init=lambda *a,**k: None
    sys.modules['colorama']=colorama
try:
    import toml  # type: ignore
except ModuleNotFoundError:
    toml=types.ModuleType('toml')
    toml.load=lambda *a,**k: {}
    toml.loads=lambda *a,**k: {}
    toml.dump=lambda *a,**k: None
    toml.dumps=lambda *a,**k: ''
    sys.modules['toml']=toml
from pathlib import Path
import os
# Isaac's Kit interpreter and the project engine share the same runtime.  The
# latter contains Replicator's optional Python dependencies, so add it only as
# a local fallback without changing the global environment.
_script_path = Path(__file__).resolve()
_engine_candidates = [
    _script_path.parent / ".engine" / "lib" / "python3.12" / "site-packages",
]
# Embodive and G1-GenieSim are sibling trees on the lab server. Walk the
# parents instead of assuming that the experiment lives directly beside the
# simulator, so optional Kit dependencies such as botocore are discoverable in
# both the repository checkout and the server mirror.
for _parent in _script_path.parents:
    _engine_candidates.extend((
        _parent / "G1-GenieSim" / ".engine" / "lib" / "python3.12" / "site-packages",
        _parent.parent / "G1-GenieSim" / ".engine" / "lib" / "python3.12" / "site-packages",
    ))
for _engine_site in _engine_candidates:
    if _engine_site.is_dir() and str(_engine_site) not in sys.path:
        sys.path.append(str(_engine_site))
        break
# The official G1 checkout keeps the benchmark package in its source tree,
# alongside this script rather than installing it into the Kit interpreter.
# Add that source root explicitly so a clean server launch uses the same
# calibration helper as the validated environment.
for _bench_root in _script_path.parent / 'genie_sim' / 'source' / 'geniesim_benchmark' / 'src', _script_path.parent / 'source' / 'geniesim_benchmark' / 'src':
    if _bench_root.is_dir() and str(_bench_root) not in sys.path:
        sys.path.insert(0, str(_bench_root))
# The normal path preloads render/graph extensions before Kit starts. A few
# headless cold starts can expose an incomplete `omni.usd` module during that
# preload. `EMBODIVE_PRELOAD_RENDER=0` keeps the same extensions but lets this
# script enable them after app-ready in a deterministic order for a retry.
if os.environ.get('EMBODIVE_PRELOAD_RENDER', '1') == '1':
    os.environ['EMBODIVE_ENABLE_RENDER'] = '1'
else:
    os.environ.pop('EMBODIVE_ENABLE_RENDER', None)
_camera_tag = os.environ.get('EMBODIVE_CAMERA_TAG', 'embodive_r32_camera_smoke')
sys.argv=[sys.argv[0],'--tag',_camera_tag,'--modes','grasp','--index','0']
import run_isaac as ri
from pxr import UsdGeom, UsdLux, Gf
import numpy as np
from geniesim_benchmark.camera_calibration import capture_calibrations
from embodive.isaac_calibration_bridge import build_local_render_calibration
from embodive.isaac_rgbd_adapter import sensor_frame_from_render_bundle

def main():
    sim=ri.Isaac(); meta=sim.reset('grasp',0,False,.034,.045,0.)
    # The native physics fixture has no render lighting. Add a render-only
    # light rig without changing robot, object, contact, or trajectory state.
    UsdLux.DomeLight.Define(sim.stage, '/EmbodiveRender/DomeLight').CreateIntensityAttr(900.0)
    distant = UsdLux.DistantLight.Define(sim.stage, '/EmbodiveRender/KeyLight')
    distant.CreateIntensityAttr(1200.0)
    distant.AddRotateXYZOp().Set(Gf.Vec3f(-35.0, 25.0, -25.0))
    if os.environ.get('EMBODIVE_OPEN_GRIPPER', '1') == '1':
        _open_joint = next((name for name in sim.joints if 'gripper_r_outer_joint1' in name), None)
        if _open_joint is None:
            raise RuntimeError('official right gripper open joint not found')
        for _ in range(180):
            sim.step({_open_joint: 0.765})
    # Optional camera placement for a meaningful target render. This uses the
    # official scripted grasp trajectory only to position the sensor. It never
    # executes a robot client command or sends a provider request.
    requested_phase = os.environ.get('EMBODIVE_CAMERA_PHASE')
    if requested_phase:
        from stage_g1 import trajectory, samples
        reached = False
        for phase, command in samples(trajectory('grasp', 0), meta['joints']):
            sim.step(command)
            if phase == requested_phase:
                reached = True
                break
        if not reached:
            raise RuntimeError(f'camera phase not found: {requested_phase}')
    import omni.kit.app
    manager=omni.kit.app.get_app().get_extension_manager()
    import carb
    carb.settings.get_settings().set_int('/app/settings/fabricDefaultStageFrameHistoryCount', 3)
    manager.set_extension_enabled_immediate('omni.usd', True)
    manager.set_extension_enabled_immediate('omni.graph.core', True)
    manager.set_extension_enabled_immediate('omni.graph.exec', True)
    manager.set_extension_enabled_immediate('omni.syntheticdata', True)
    manager.set_extension_enabled_immediate('omni.hydra.usdrt_delegate', True)
    manager.set_extension_enabled_immediate('omni.replicator.core', True)
    import omni.usd
    attached=[]
    def _on_attached(ok, error):
        attached.append((bool(ok), str(error)))
    attached_call=manager is not None and omni.usd.get_context().attach_stage_with_callback(
        sim.stage_id.ToLongInt(), _on_attached
    )
    ri.app.update()
    for _ in range(30):
        ri.app.update()
        if attached:
            break
    if not attached or not attached[0][0] or omni.usd.get_context().get_stage() is None:
        raise RuntimeError({'stage_attach': attached, 'call_return': attached_call})
    # SyntheticData builds its graph asynchronously after the in-memory stage
    # is attached. Give Kit a fixed warm-up window before creating annotators,
    # otherwise a clean headless launch can fail with an invalid Py_Graph even
    # though the extensions themselves loaded successfully.
    for _ in range(60):
        ri.app.update()
    import omni.replicator.core as rep
    cams=[str(p.GetPath()) for p in sim.stage.Traverse() if p.IsA(UsdGeom.Camera)]
    if not cams: raise RuntimeError('no official camera prim in G1 stage')
    print('CAMERAS', cams, flush=True)
    requested_camera = os.environ.get('EMBODIVE_CAMERA_PATH')
    camera = requested_camera if requested_camera in cams else next((p for p in cams if p.endswith('/Head_Camera')), cams[0])
    camera_prim = sim.stage.GetPrimAtPath(camera)
    def _prim_attr(name, default=None):
        attr = camera_prim.GetAttribute(name)
        value = attr.Get() if attr else None
        return default if value is None else value
    camera_prim_metadata = {
        'lens_model': _prim_attr('omni:lensdistortion:model', 'pinhole'),
        'projection': _prim_attr('projection', 'perspective'),
        'camera_projection_type': _prim_attr('cameraProjectionType', 'pinhole'),
        'applied_schemas': [str(x) for x in camera_prim.GetAppliedSchemas()],
    }
    visible_target_fixture = None
    visible_target_fixtures = []
    if os.environ.get('EMBODIVE_VISIBLE_TARGET', '0') == '1':
        # Experiment input only. The scorer knows this placement, while the
        # RGB-D tracker and provider boundary see only the rendered pixels.
        _cache = UsdGeom.XformCache(0.0)
        _camera_world = np.asarray(_cache.GetLocalToWorldTransform(camera_prim), dtype=float).T
        _distance = float(os.environ.get('EMBODIVE_VISIBLE_TARGET_DISTANCE_M', '0.70'))
        _screen_y_offset = float(os.environ.get('EMBODIVE_VISIBLE_TARGET_Y_M', '-0.20'))
        # USD cameras look down their local -Z axis and local +Y is up.  A
        # negative Y offset keeps the fixture in the lower image band used by
        # the prototype detector while remaining scorer-only.
        _layout = os.environ.get('EMBODIVE_VISIBLE_TARGET_LAYOUT', 'single')
        if _layout == 'quad':
            # A fixed same-frame diagnostic target. The offsets are deliberately
            # known before rendering and span the centre plus mid-field in both
            # axes. They are scorer-only and never enter the provider boundary.
            _offsets = [(-0.22, -0.16), (0.22, -0.16),
                        (-0.22, 0.16), (0.22, 0.16)]
        elif _layout == 'single':
            _offsets = [(0.0, _screen_y_offset)]
        else:
            raise RuntimeError(f'unsupported visible target layout: {_layout}')
        for _index, (_screen_x, _screen_y) in enumerate(_offsets):
            _center = (_camera_world[:3, 3] - _camera_world[:3, 2] * _distance
                       + _camera_world[:3, 0] * _screen_x
                       + _camera_world[:3, 1] * _screen_y)
            _target_path = '/EmbodiveTask/VisibleTarget' if _layout == 'single' else f'/EmbodiveTask/VisibleTarget{_index:02d}'
            _target = UsdGeom.Cube.Define(sim.stage, _target_path)
            _target.CreateSizeAttr(1.0)
            _target.AddTranslateOp().Set(Gf.Vec3d(*_center))
            _marker_size = 0.055 if _layout == 'single' else 0.012
            _target.AddScaleOp().Set(Gf.Vec3f(_marker_size, _marker_size, _marker_size))
            _target.CreateDisplayColorAttr([Gf.Vec3f(0.95, 0.12, 0.02)])
            visible_target_fixtures.append({
                'path': _target_path,
                'center_m': [float(x) for x in _center],
                'size_m': [_marker_size, _marker_size, _marker_size],
                'camera_axis_distance_m': _distance,
                'camera_local_x_offset_m': _screen_x,
                'camera_local_y_offset_m': _screen_y,
                'scorer_only': True,
            })
        visible_target_fixture = visible_target_fixtures[0]
    p=Path('results')/_camera_tag
    p.mkdir(parents=True,exist_ok=True)
    render_size = (int(os.environ.get('EMBODIVE_RENDER_WIDTH', '320')),
                   int(os.environ.get('EMBODIVE_RENDER_HEIGHT', '240')))
    if min(render_size) < 64 or max(render_size) > 2048:
        raise RuntimeError(f'invalid render size: {render_size}')
    product=rep.create.render_product(camera,render_size)
    rgb=rep.AnnotatorRegistry.get_annotator('rgb')
    depth=rep.AnnotatorRegistry.get_annotator('distance_to_image_plane')
    depth_camera=rep.AnnotatorRegistry.get_annotator('distance_to_camera')
    params=rep.AnnotatorRegistry.get_annotator('camera_params')
    pointcloud = None
    pointcloud_error = None
    try:
        pointcloud = rep.AnnotatorRegistry.get_annotator('pointcloud')
        pointcloud.attach([product])
    except Exception as exc:
        pointcloud = None
        pointcloud_error = repr(exc)
    rgb.attach([product]); depth.attach([product]); depth_camera.attach([product]); params.attach([product])
    print('RENDER_PRODUCT', camera, flush=True)
    rep.orchestrator.step()
    # Headless Kit may not expose wait_until_complete even with the viewport
    # extensions loaded. Bound the wait by a fixed number of app frames.
    for _ in range(120): ri.app.update()
    image=np.asarray(rgb.get_data())
    dep_plane=np.asarray(depth.get_data()).squeeze()
    dep_camera=np.asarray(depth_camera.get_data()).squeeze()
    pointcloud_data = None
    if pointcloud is not None:
        try:
            pointcloud_data = np.asarray(pointcloud.get_data())
        except Exception as exc:
            pointcloud_error = repr(exc)
    pointcloud_usable = bool(
        pointcloud_data is not None and pointcloud_data.size > 0
        and pointcloud_data.ndim >= 2 and pointcloud_data.shape[-1] >= 3
    )
    plane_fraction = float((np.isfinite(dep_plane) & (dep_plane > 1e-8)).mean())
    camera_fraction = float((np.isfinite(dep_camera) & (dep_camera > 1e-8)).mean())
    if plane_fraction >= 0.01 or camera_fraction < plane_fraction:
        dep, depth_source = dep_plane, 'distance_to_image_plane'
    else:
        dep, depth_source = dep_camera, 'distance_to_camera'
    print('RENDER_SHAPES', list(image.shape), list(dep.shape), flush=True)
    depth_finite_fraction = float((np.isfinite(dep) & (dep > 1e-8)).mean())
    depth_zero_or_near_zero_fraction = float((np.isfinite(dep) & (dep <= 1e-8)).mean())
    rgb_visible_fraction = float(np.any(image[..., :3] > 0, axis=-1).mean())
    rgb_signal = image[..., :3].astype(np.float32)
    rgb_signal_min = float(rgb_signal.min())
    rgb_signal_max = float(rgb_signal.max())
    rgb_signal_std = float(rgb_signal.std())
    rgb_signal_range = rgb_signal_max - rgb_signal_min
    if depth_finite_fraction < 0.01 or rgb_visible_fraction < 0.01:
        out={'camera':camera,'rgb_shape':list(image.shape),'depth_shape':list(dep.shape),
             'calibration_available':False,'provider_truth_inputs':False,
             'physical_robot_commands':0,'visual_closed_loop':'sensor_boundary_negative',
             'reason':'render product contains no usable RGB-D pixels',
             'depth_source':depth_source,
             'depth_plane_finite_fraction':plane_fraction,
             'depth_camera_finite_fraction':camera_fraction,
             'depth_finite_fraction':depth_finite_fraction,
             'depth_zero_or_near_zero_fraction': depth_zero_or_near_zero_fraction,
             'rgb_visible_fraction':rgb_visible_fraction,
             'rgb_signal_min':rgb_signal_min,'rgb_signal_max':rgb_signal_max,
             'rgb_signal_std':rgb_signal_std,'rgb_signal_range':rgb_signal_range,
             'camera_prim_metadata':camera_prim_metadata,
             'visible_target_fixture':visible_target_fixture,
             'visible_target_fixtures':visible_target_fixtures,
             'pointcloud_transport_created':pointcloud is not None,
             'pointcloud_usable':pointcloud_usable,
             'pointcloud_shape':list(pointcloud_data.shape) if pointcloud_data is not None else None,
             'pointcloud_finite_fraction':float(np.isfinite(pointcloud_data).all(axis=-1).mean()) if pointcloud_data is not None and pointcloud_data.ndim >= 2 and pointcloud_data.shape[-1] >= 3 else None,
             'pointcloud_error':pointcloud_error}
        np.save(p/'rgb.npy', image); np.save(p/'depth.npy', dep)
        if pointcloud_data is not None: np.save(p/'pointcloud.npy', pointcloud_data)
        (p/'summary.json').write_text(json.dumps(out,indent=2)+'\n',encoding='utf-8')
        print(json.dumps(out,indent=2), flush=True)
        sim.close(p)
        raise RuntimeError(out)
    _param_probe = params.get_data()
    if isinstance(_param_probe, dict):
        _param_summary = {}
        for _key, _value in _param_probe.items():
            _arr = np.asarray(_value)
            _param_summary[_key] = {'shape': list(_arr.shape), 'value': _arr.reshape(-1)[:8].tolist()}
    else:
        _arr = np.asarray(_param_probe)
        _param_summary = {'type': type(_param_probe).__name__, 'shape': list(_arr.shape),
                          'value': _arr.reshape(-1)[:8].tolist()}
    print('CAMERA_PARAMS', json.dumps(_param_summary, default=str), flush=True)
    calibration=capture_calibrations(sim.stage,{'cam':image},{'cam':dep},
                                    {'cam':camera},{'cam':params},'/G1/base_link')
    calibration_bridge_used = False
    calibration_bridge_error = None
    if (not calibration.get('cam',{}).get('available',False)
            and os.environ.get('EMBODIVE_ALLOW_EXPLICIT_MODEL_BRIDGE', '0') == '1'):
        try:
            cache = UsdGeom.XformCache(0.0)
            camera_world = np.asarray(cache.GetLocalToWorldTransform(camera_prim), dtype=float).T
            base_world = np.asarray(cache.GetLocalToWorldTransform(
                sim.stage.GetPrimAtPath('/G1/base_link')), dtype=float).T
            local_record = build_local_render_calibration(
                camera_path=camera, base_path='/G1/base_link',
                camera_prim_metadata=camera_prim_metadata, params=_param_probe,
                camera_world=camera_world, base_world=base_world,
                rgb=image, depth=dep,
                snapshot_id=str(calibration.get('cam',{}).get('snapshot_id','')),
                depth_annotator=depth_source,
            )
            calibration = {'cam': local_record}
            calibration_bridge_used = True
        except Exception as exc:
            calibration_bridge_error = repr(exc)
    if not calibration.get('cam',{}).get('available',False):
        out={'camera':camera,'rgb_shape':list(image.shape),'depth_shape':list(dep.shape),
             'calibration_available':False,'calibration':calibration,
             'provider_truth_inputs':False,'physical_robot_commands':0,
             'visual_closed_loop':'sensor_boundary_negative',
             'reason':'official camera calibration unavailable',
             'depth_source':depth_source,
             'depth_plane_finite_fraction':plane_fraction,
             'depth_camera_finite_fraction':camera_fraction,
             'depth_finite_fraction':depth_finite_fraction,
             'depth_zero_or_near_zero_fraction': depth_zero_or_near_zero_fraction,
             'rgb_visible_fraction':rgb_visible_fraction,
             'rgb_signal_min':rgb_signal_min,'rgb_signal_max':rgb_signal_max,
             'rgb_signal_std':rgb_signal_std,'rgb_signal_range':rgb_signal_range,
             'camera_prim_metadata':camera_prim_metadata,
             'visible_target_fixture':visible_target_fixture,
             'visible_target_fixtures':visible_target_fixtures,
             'calibration_bridge_used':calibration_bridge_used,
             'calibration_bridge_error':calibration_bridge_error}
        np.save(p/'rgb.npy', image); np.save(p/'depth.npy', dep)
        if pointcloud_data is not None: np.save(p/'pointcloud.npy', pointcloud_data)
        (p/'calibration.json').write_text(json.dumps(calibration,indent=2),encoding='utf-8')
        (p/'summary.json').write_text(json.dumps(out,indent=2)+'\n',encoding='utf-8')
        print(json.dumps(out,indent=2), flush=True)
        sim.close(p)
        raise RuntimeError(out)
    calibration['cam']['depth_kind'] = depth_source
    # The bridge binds scene-unit conversion to metersPerSceneUnit. Do not
    # replace it with the millimetre scale used by physical RGB-D drivers.
    calibration['cam'].setdefault('depth_unit_source', 'isaac_replicator_distance_annotator_meters')
    calibration['cam'].setdefault('depth_annotator', depth_source)
    calibration['cam'].setdefault('depth_dtype', str(dep.dtype))
    calibration['cam'].setdefault('depth_encoding', 'float32_meters')
    frame=sensor_frame_from_render_bundle(
        {'images':{'cam':image},'depth':{'cam':dep},'calibration':calibration},
        epoch='r32-camera-1',seq=0,capture_time_ns=0,arrival_time_ns=1,
        stream_id='official_g1_rgbd',sync_group_id='render-0',
        calibration_digest=calibration['cam']['snapshot_id'],tracks=[],fresh_until_ns=100)
    out={'camera':camera,'rgb_shape':list(image.shape),'depth_shape':list(dep.shape),
         'calibration_available':calibration['cam']['available'],
         'calibration_snapshot_id':calibration['cam']['snapshot_id'],
         'frame_digest':frame.frame_digest,'provider_truth_inputs':False,
         'physical_robot_commands':0,'visual_closed_loop':'sensor_boundary_smoke',
         'usd_context_stage_id':omni.usd.get_context().get_stage_id(),
         'rgb_sha256':hashlib.sha256(image.tobytes()).hexdigest(),
         'depth_sha256':hashlib.sha256(dep.tobytes()).hexdigest(),
         'depth_finite_fraction':depth_finite_fraction,
         'depth_zero_or_near_zero_fraction': depth_zero_or_near_zero_fraction,
         'rgb_visible_fraction':rgb_visible_fraction,
         'depth_source': depth_source,
         'depth_plane_finite_fraction': plane_fraction,
         'depth_camera_finite_fraction': camera_fraction,
         'rgb_signal_min': rgb_signal_min,
         'rgb_signal_max': rgb_signal_max,
         'rgb_signal_std': rgb_signal_std,
         'rgb_signal_range': rgb_signal_range,
         'camera_prim_metadata': camera_prim_metadata,
         'visible_target_fixture': visible_target_fixture,
         'visible_target_fixtures': visible_target_fixtures,
         'calibration_bridge_used': calibration_bridge_used,
         'calibration_bridge_error': calibration_bridge_error,
         'pointcloud_transport_created': pointcloud is not None,
         'pointcloud_usable': pointcloud_usable,
         'pointcloud_shape': list(pointcloud_data.shape) if pointcloud_data is not None else None,
         'pointcloud_finite_fraction': float(np.isfinite(pointcloud_data).all(axis=-1).mean()) if pointcloud_data is not None and pointcloud_data.ndim >= 2 and pointcloud_data.shape[-1] >= 3 else None,
         'pointcloud_error': pointcloud_error}
    np.save(p/'rgb.npy', image)
    np.save(p/'depth.npy', dep)
    if pointcloud_data is not None: np.save(p/'pointcloud.npy', pointcloud_data)
    (p/'calibration.json').write_text(json.dumps(calibration,indent=2), encoding='utf-8')
    (p/'summary.json').write_text(json.dumps(out,indent=2)); print(json.dumps(out,indent=2))
    sim.close(p)
if __name__=='__main__':
    try:
        main()
    except BaseException as exc:
        print('CAMERA_SMOKE_ERROR', repr(exc), flush=True)
        traceback.print_exc()
        raise
    finally:
        ri.app.close()
