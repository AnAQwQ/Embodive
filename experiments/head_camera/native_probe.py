"""Isaac Sim 5.1 RTX sensor test. No asset edits, no cloud and no hardware.

Run from a new, empty output directory with the installed Isaac Sim interpreter.
Set G1_FIXTURE to the prepared G1-GenieSim directory containing stage_g1.py,
task_assets.py, genie_sim and GenieSimAssets. Set G1_BRIDGE to the directory
containing g1_bins_sim.py and g1_bins.py, and G1_BINS_DEST to the directory
containing the initial scene plan.json. No trajectories are executed. Set
G1_OBSERVATION_POSE=0 to use the original partially occluded initial view.
"""
import hashlib
from importlib.metadata import version, PackageNotFoundError
import json
import os
from pathlib import Path
import sys
import time
import traceback

T0 = time.monotonic()
HERE = Path(__file__).resolve().parent
BASE = HERE.parent.parent
FIXTURE = Path(os.getenv("G1_FIXTURE", BASE / "G1-GenieSim")).resolve()
BRIDGE = Path(os.getenv("G1_BRIDGE", BASE / "G1-Bridge")).resolve()
SOURCE = Path(os.getenv("G1_BINS_DEST", BRIDGE / "results/exec_g1_color_a")).resolve()
HEAD = "/G1/head_link2/Head_Camera"
SIZE = (1280, 800)
OUT = Path.cwd().resolve()
if set(p.name for p in OUT.iterdir()) - {"source.py", "kit.log"}:
    raise RuntimeError("Run in a fresh, empty output directory")
if not (SOURCE/"plan.json").is_file():
    raise FileNotFoundError("Missing G1_BINS_DEST/plan.json")
OBSERVE = os.getenv("G1_OBSERVATION_POSE", "1") == "1"
os.environ["G1_BINS_DEST"] = str(SOURCE)
os.environ["GENIESIM_ASSETS_PATH"] = str(FIXTURE / "GenieSimAssets")
sys.path[:0] = [str(BRIDGE), str(FIXTURE), str(FIXTURE/"genie_sim/source/geniesim_benchmark/src")]


def marker(msg):
    print("HEAD_PROBE", round(time.monotonic()-T0, 3), msg, flush=True)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def save(name, obj):
    (OUT / name).write_text(json.dumps(obj, indent=2, allow_nan=False))


def package_version():
    for name in ("isaacsim", "isaacsim-core", "isaacsim-kernel"):
        try:
            return version(name)
        except PackageNotFoundError:
            continue
    raise RuntimeError("Unable to identify Isaac Sim version")


marker("start")
import isaacsim
from isaacsim import SimulationApp
app = SimulationApp(dict(headless=True, renderer="RaytracedLighting", width=640, height=400,
                         multi_gpu=False, active_gpu=0, fast_shutdown=True, sync_loads=False,
                         extra_args=[
                             "--/app/extensions/registryEnabled=false",
                             "--/app/enableTelemetry=false", "--/privacy/consent/usage=false",
                             "--/app/settings/persistent=false", "--/app/file/ignoreUnsavedOnExit=true",
                             "--/plugins/carb.tasking.plugin/threadCount=8",
                             "--/persistent/isaac/asset_root/default=" + str(FIXTURE / "GenieSimAssets"),
                             "--/app/fastShutdown=true", "--enable", "omni.replicator.core"]))
marker("kit_ready")


def run():
    import numpy as np
    from PIL import Image
    import carb
    import omni.usd
    import omni.timeline
    import omni.physx
    import omni.replicator.core as rep
    from pxr import UsdGeom, UsdLux, PhysxSchema, Gf
    import g1_bins_sim
    import stage_g1
    context = omni.usd.get_context()
    stage = context.get_stage()
    if stage is None or not stage.GetRootLayer().anonymous:
        context.new_stage()
        stage = context.get_stage()
    assert stage.GetRootLayer().anonymous and not stage.GetPrimAtPath("/G1")
    model, joints = g1_bins_sim.build(stage)
    # Retraction is an initial state override in this anonymous stage only.
    # Original shoulder angles put the two fingertips across the outer blocks.
    initial = dict(model["joints"])
    overrides = {}
    if OBSERVE:
        for name, delta in (("idx21_arm_l_joint1", .285), ("idx61_arm_r_joint1", -.285)):
            target = float(initial[name]) + delta
            stage_g1.set_drive(joints, name, target, init=True)
            overrides[name] = dict(original_rad=initial[name], observed_target_rad=target)
    scene = PhysxSchema.PhysxSceneAPI.Apply(stage.GetPrimAtPath("/physicsScene"))
    scene.CreateTimeStepsPerSecondAttr(240)
    scene.CreateEnableGPUDynamicsAttr(False)
    scene.CreateBroadphaseTypeAttr("MBP")
    scene.CreateSolverTypeAttr("TGS")
    scene.CreateEnableStabilizationAttr(True)
    UsdLux.DomeLight.Define(stage, "/ProbeLights/Ambient").CreateIntensityAttr(280.)
    key = UsdLux.DistantLight.Define(stage, "/ProbeLights/Key")
    key.CreateIntensityAttr(430.)
    key.AddRotateXYZOp().Set(Gf.Vec3f(0., 27., 0.))
    prim = stage.GetPrimAtPath(HEAD)
    assert prim and prim.IsA(UsdGeom.Camera)
    prefix = "omni:lensdistortion:opencvPinhole:"
    nominal = {}
    for attribute in prim.GetAttributes():
        name = attribute.GetName()
        if name.startswith(prefix) or name in ("horizontalAperture", "verticalAperture", "focalLength"):
            v = attribute.Get()
            if v is not None:
                nominal[name.removeprefix(prefix)] = np.asarray(v).tolist()
    save("camera_authored.json",dict(attributes=nominal,schemas=prim.GetAppliedSchemas()))
    marker("stage_ready")
    rep.orchestrator.set_capture_on_play(False)
    rp = rep.create.render_product(HEAD, SIZE, name="G1HeadNative")
    marker("product " + str(rp.path))
    annotators = {}
    for name in ("rgb", "distance_to_image_plane", "CameraParams"):
        ann = rep.AnnotatorRegistry.get_annotator(name)
        ann.attach([rp])
        annotators[name] = ann
    ticks = []
    def step(dt):
        ticks.append(float(dt))
    listener = omni.physx.get_physx_interface().subscribe_physics_step_events(step)
    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    for i in range(180):
        app.update()
        if len(ticks) >= 240:
            break
    timeline.pause()
    app.update()
    before = len(ticks)
    marker(f"physics_steps {before}")
    assert before > 0
    def state():
        return dict(physics_steps=len(ticks), physics_s=sum(ticks), timeline_s=timeline.get_current_time(),
                    elapsed_s=time.monotonic()-T0, unix_s=time.time())
    captures = []
    for i in range(3):
        t = state()
        rep.orchestrator.step(rt_subframes=8, delta_time=0., pause_timeline=True)
        rgb = np.array(annotators["rgb"].get_data(), copy=True)
        depth = np.array(annotators["distance_to_image_plane"].get_data(), copy=True).squeeze()
        cam = annotators["CameraParams"].get_data()
        capture = dict(index=i, before=t, after=state(), rgb_shape=rgb.shape, depth_shape=depth.shape,
                       mean=float(rgb.mean()) if rgb.size else 0.)
        captures.append(capture)
        marker(f"capture_{i} {rgb.shape} {depth.shape} t={len(ticks)}")
    assert rgb.shape[:2] == SIZE[::-1] and rgb.ndim == 3 and rgb.dtype == np.uint8
    assert depth.shape == SIZE[::-1] and depth.dtype.kind == 'f'
    rgb = np.ascontiguousarray(rgb[:, :, :3])
    valid = np.isfinite(depth) & (depth > .01) & (depth < 5.)
    image = Image.fromarray(rgb)
    image.save(OUT/"head.png")
    image.save(OUT/"head.jpg", quality=93, subsampling=0)
    image.resize((768,480),Image.Resampling.LANCZOS).save(OUT/"preview.jpg",quality=90,subsampling=0)
    np.save(OUT/"depth_m.npy", depth, allow_pickle=False)
    camera = {str(k):np.asarray(v).tolist() for k,v in cam.items()
              if np.asarray(v).dtype.kind in "ibuf" and np.all(np.isfinite(v))}
    save("camera_params.json",camera)
    marker("params " + str(list(cam.keys()))[:500])
    assert "cameraViewTransform" in camera and "cameraProjection" in camera
    transform = np.asarray(camera["cameraViewTransform"],float).reshape(4,4)
    proj = np.asarray(camera["cameraProjection"],float).reshape(4,4)
    T = np.linalg.inv(transform.T) @ np.diag([1.,-1.,-1.,1.])
    # Gf's view/projection transforms operate on row vectors. K only describes
    # the linear projection, not any lens-distortion shader.
    K = [[SIZE[0]*proj[0,0]/2,0.,SIZE[0]*(1-proj[2,0])/2],
         [0.,SIZE[1]*proj[1,1]/2,SIZE[1]*(1+proj[2,1])/2],[0.,0.,1.]]
    stats = dict(shape=rgb.shape, rgb_std=float(rgb.std()), rgb_mean=float(rgb.mean()),
                 valid_depth_pixels=int(valid.sum()), depth_p05_p50_p95_m=np.percentile(
                     depth[valid],[5,50,95]).tolist() if valid.any() else [],
                 rgb_sha256=hashlib.sha256(rgb.tobytes()).hexdigest())
    marker("stats " + str(stats))
    passed = (len(ticks)==before and before>=240 and stats["rgb_std"]>10 and valid.mean()>.02
              and np.all(np.isfinite(T)) and K[0][0]>0 and K[1][1]>0)
    renderer = carb.settings.get_settings().get("/rtx/rendermode")
    result = dict(task="fresh_G1_RTX_head_camera_probe",success=bool(passed),
        hardware_commands=0,cloud_requests=0,motion_commands=0,simulation_only=True,
        source="fresh physics stage, plan initial layout with explicit observation pose overrides",
        initial_joint_overrides=overrides, isaacsim_version=package_version(),
        physics="CPU PhysX TGS 240 Hz",head_stage_sha256=sha(Path(stage_g1.__file__)),
        scene_builder_sha256=sha(Path(g1_bins_sim.__file__)),
        plan_sha256=sha(SOURCE/"plan.json"),robot_asset_sha256=sha(Path(model["model"])),
        script_sha256=sha(Path(__file__)),camera_path=HEAD,product=str(rp.path),resolution=SIZE,
        renderer=renderer,renderer_requested="RaytracedLighting",stats=stats,clock=state(),
        captures=captures,dt_s=[min(ticks),max(ticks)],K_linear=K,T_world_cv=T.tolist(),
        files={name:sha(OUT/name) for name in ("head.png","head.jpg","preview.jpg","depth_m.npy",
                                               "camera_authored.json","camera_params.json")})
    for ann in annotators.values():
        ann.detach([rp.path])
    rp.destroy()
    listener = None
    save("summary.json",result)
    marker(f"done {passed} {renderer} K={K} xyz={T[:3,3]}")


try:
    run()
except Exception:
    (OUT/"error.txt").write_text(traceback.format_exc()[-2200:])
    marker("failed")
    raise
finally:
    app.close()
