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
_engine_candidates = (
    Path(__file__).resolve().parent / ".engine" / "lib" / "python3.12" / "site-packages",
    Path(__file__).resolve().parents[1] / "G1-GenieSim" / ".engine" / "lib" / "python3.12" / "site-packages",
)
for _engine_site in _engine_candidates:
    if _engine_site.is_dir() and str(_engine_site) not in sys.path:
        sys.path.append(str(_engine_site))
        break
# Ask the shared Genie Sim runner to enable its render/graph extensions before
# Kit starts. Enabling them only after app-ready is too late for SDGPipeline.
os.environ['EMBODIVE_ENABLE_RENDER'] = '1'
_camera_tag = os.environ.get('EMBODIVE_CAMERA_TAG', 'embodive_r32_camera_smoke')
sys.argv=[sys.argv[0],'--tag',_camera_tag,'--modes','grasp','--index','0']
import run_isaac as ri
from pxr import UsdGeom, UsdLux, Gf
import numpy as np
from geniesim_benchmark.camera_calibration import capture_calibrations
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
    import omni.replicator.core as rep
    cams=[str(p.GetPath()) for p in sim.stage.Traverse() if p.IsA(UsdGeom.Camera)]
    if not cams: raise RuntimeError('no official camera prim in G1 stage')
    print('CAMERAS', cams, flush=True)
    requested_camera = os.environ.get('EMBODIVE_CAMERA_PATH')
    camera = requested_camera if requested_camera in cams else next((p for p in cams if p.endswith('/Head_Camera')), cams[0])
    product=rep.create.render_product(camera,(320,240))
    rgb=rep.AnnotatorRegistry.get_annotator('rgb')
    depth=rep.AnnotatorRegistry.get_annotator('distance_to_image_plane')
    depth_camera=rep.AnnotatorRegistry.get_annotator('distance_to_camera')
    params=rep.AnnotatorRegistry.get_annotator('camera_params')
    rgb.attach([product]); depth.attach([product]); depth_camera.attach([product]); params.attach([product])
    print('RENDER_PRODUCT', camera, flush=True)
    rep.orchestrator.step()
    # Headless Kit may not expose wait_until_complete even with the viewport
    # extensions loaded. Bound the wait by a fixed number of app frames.
    for _ in range(120): ri.app.update()
    image=np.asarray(rgb.get_data())
    dep_plane=np.asarray(depth.get_data()).squeeze()
    dep_camera=np.asarray(depth_camera.get_data()).squeeze()
    plane_fraction = float(np.isfinite(dep_plane).mean())
    camera_fraction = float(np.isfinite(dep_camera).mean())
    if plane_fraction >= 0.01 or camera_fraction < plane_fraction:
        dep, depth_source = dep_plane, 'distance_to_image_plane'
    else:
        dep, depth_source = dep_camera, 'distance_to_camera'
    print('RENDER_SHAPES', list(image.shape), list(dep.shape), flush=True)
    depth_finite_fraction = float(np.isfinite(dep).mean())
    rgb_visible_fraction = float(np.any(image[..., :3] > 0, axis=-1).mean())
    if depth_finite_fraction < 0.01 or rgb_visible_fraction < 0.01:
        raise RuntimeError({'camera': camera, 'depth_finite_fraction': depth_finite_fraction,
                            'rgb_visible_fraction': rgb_visible_fraction,
                            'reason': 'render product contains no usable RGB-D pixels'})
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
    if not calibration.get('cam',{}).get('available',False):
        raise RuntimeError({'camera':camera,'calibration':calibration})
    calibration['cam']['depth_kind'] = depth_source
    if depth_source == 'distance_to_camera':
        calibration['cam']['depth_scale_m'] = 1.0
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
         'rgb_visible_fraction':rgb_visible_fraction,
         'depth_source': depth_source,
         'depth_plane_finite_fraction': plane_fraction,
         'depth_camera_finite_fraction': camera_fraction}
    p=Path('results')/_camera_tag;p.mkdir(parents=True,exist_ok=True)
    np.save(p/'rgb.npy', image)
    np.save(p/'depth.npy', dep)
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
