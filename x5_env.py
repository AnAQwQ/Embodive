"""Local single-layout adapter for RoboDojo general_pickup, Isaac Sim 5.1.

Use a dedicated simulation process in the RoboDojo Python environment.
Set ROBODOJO_ROOT if the checkout is not in or beside the working directory.

    with X5Env() as runner:
        observation = runner.reset(layout=7)
        runner.step(observation["q"])  # one 25 Hz hold command
        observation = runner.observe()
        metrics = runner.judge()      # evaluator only

q = [left joints 1..6, left opening, right joints 1..6, right opening].
Arm targets are radians. Opening is normalized, 0 closed and 1 open.
The standard observation reports committed gripper commands, not jaw positions.
"""

from __future__ import annotations

import argparse
from collections.abc import Mapping
from functools import partial
import os
from pathlib import Path
import sys
from types import ModuleType

import numpy as np


TASK = "general_pickup"
SIDES = ("left", "right")
CAMERAS = {"head": "cam_head", "left": "cam_left_wrist", "right": "cam_right_wrist"}
JOINTS = {f"{side}_{part}_joint_state": size for side in SIDES for part, size in (("arm", 6), ("ee", 1))}


def _checkout(root):
    root = root or os.environ.get("ROBODOJO_ROOT")
    here = Path(__file__).resolve().parent
    candidates = [Path(root).expanduser()] if root else [
        Path.cwd(), Path.cwd() / "RoboDojo", here / "RoboDojo", here.parent / "RoboDojo"
    ]
    for candidate in candidates:
        if (candidate / "env_cfg/arx_x5.yml").is_file():
            return candidate.resolve()
    raise FileNotFoundError("Set ROBODOJO_ROOT to the RoboDojo checkout containing env_cfg/arx_x5.yml")


def _launch(root, device, extra_kit_args):
    sys.path.insert(0, str(root))
    # Some installations expose the pinned Isaac Lab checkout via PYTHONPATH
    # instead of editable installs. No extensions are imported before Kit.
    source = root / "third_party/IsaacLab/source"
    for package in ("isaaclab", "isaaclab_assets", "isaaclab_tasks", "isaaclab_rl"):
        if (source / package / package).is_dir():
            sys.path.append(str(source / package))
    from isaaclab.app import AppLauncher
    from env.camera_manager.capture.render_sync import add_zero_delay_kit_args

    parser = argparse.ArgumentParser(add_help=False)
    AppLauncher.add_app_launcher_args(parser)
    args = parser.parse_args(["--headless", "--enable_cameras", "--device", device])
    args.video = True
    args.kit_args = extra_kit_args
    add_zero_delay_kit_args(args)
    return AppLauncher(args)


def _task_class():
    # RobotManager imports this symbol eagerly even for need_planner=False.
    # Scope the placeholder to the task import. Any unexpected planning call
    # must fail immediately, never silently replace an IK or physics result.
    from task.RoboDojo.task_registry import load_task_class

    class NoPlanner:
        def __init__(self, *args, **kwargs):
            raise RuntimeError("The X5 adapter only supports joint targets. cuRobo is disabled.")

    name = "env.planner_manager.curobo_planner"
    shim = ModuleType(name)
    shim.CuroboPlanner = NoPlanner
    sys.modules.setdefault(name, shim)
    try:
        _, task = load_task_class(TASK)
    finally:
        if sys.modules.get(name) is shim:
            del sys.modules[name]
    return task


def _config(root, seed):
    from omegaconf import OmegaConf
    from utils.load_file import load_yaml
    from utils.pipeline_utils import process_config, process_randomization

    config = root / "env_cfg"
    evaluation = load_yaml(str(config / "arx_x5.yml"))
    evaluation.update(task_name=TASK, num_envs=1, seed=int(seed), eval_batch=False)
    settings = {
        section: load_yaml(str(config / section / (file_name + ".yml")))
        for section, file_name in evaluation["config"].items()
    }
    settings["task_env"] = load_yaml(str(root / "task/RoboDojo/config/general_pickup.yml"))
    settings["eval_cfg"] = evaluation
    cfg = OmegaConf.create(settings)
    cfg.sim.scene.num_envs = 1
    cfg, _ = process_config(process_randomization(cfg), task_name=TASK)
    cfg.sim.seed = [0]
    cfg.camera.default_frequency = cfg.eval_cfg.observation.collect_freq
    if cfg.camera.default_frequency != 25 or cfg.sim.dt != 0.004:
        raise RuntimeError("Expected RoboDojo 25 Hz observations and 250 Hz simulation")
    if len(cfg.robot.robots) != 2 or any(r.robot_name != "x5" for r in cfg.robot.robots):
        raise RuntimeError("Expected the dual_x5 configuration")
    for robot in cfg.robot.robots:
        robot.need_planner = False
    return cfg


def _vector(state):
    parts = []
    for key, size in JOINTS.items():
        part = np.asarray(state[key]).reshape(-1)
        if part.size != size or part.dtype.kind not in "iuf":
            raise ValueError(f"Expected {size} real values for {key}")
        parts.append(part)
    return np.concatenate(parts).astype(np.float64)


def _trajectory(q):
    if isinstance(q, Mapping):
        if set(q) != set(JOINTS):
            raise ValueError(f"Expected joint target keys {tuple(JOINTS)}")
        q = _vector(q)
    rows = np.asarray(q)
    if rows.ndim == 1:
        rows = rows[None, :]
    if rows.ndim != 2 or rows.shape[1] != 14 or not len(rows) or rows.dtype.kind not in "iuf":
        raise ValueError("Expected (14,) or (T, 14) joint targets")
    if not np.isfinite(rows).all():
        raise ValueError("Non-finite joint targets")
    return rows.astype(np.float64, copy=False)


def _single_camera_rgb(view, annotator_type, *, tiled=False, out=None):
    """One environment is exactly one tile. Read its native RGBA pixels.

    RoboDojo normally launches a Warp kernel to unpack multiple environments.
    With one tile only the batch dimension is needed. Keep the annotator and
    ObsManager's RGBA -> RGB logic, without the redundant kernel or its buffer.
    """
    if len(view.prims) != 1 or tiled or annotator_type != "rgb":
        raise ValueError("X5 requires one untiled environment and RGB observations")
    raw = view._annotators["rgba"].get_data(device="cpu")
    data, info = (raw["data"], raw["info"]) if isinstance(raw, dict) else (raw, {})
    array = np.asarray(data.numpy() if hasattr(data, "numpy") else data)
    width, height = view.camera_resolution
    if array.size != height * width * 4 or array.dtype != np.uint8:
        raise RuntimeError(f"Expected an RGBA8 tile, got {array.shape}, {array.dtype}")
    return array.reshape(1, height, width, 4).copy(), info


def _interpolate(manager, row, substeps):
    """Joint-only equivalent of EvalEnv.process_control_info from RoboDojo."""
    controls = [{} for _ in range(substeps)]
    count = int(substeps * 0.8)
    for side, target in zip(SIDES, row.reshape(2, 7)):
        robot = manager.get_robot_by_arm_name(side + "_arm")
        arm = manager.process_name(robot.arm_name)
        grip = manager.process_name(robot.gripper_name)
        current = np.asarray(manager.get_joint(robot, env_idx_list=[0])[0])
        opening = manager.control_manager.get_last_commanded_gripper(0, grip)
        if opening is None:
            opening = manager.get_end_effector_real_val(robot, env_idx_list=[0])[0][0]
        lo, hi = robot.gripper_scale
        norm = float(np.clip(target[6], 0, 1))
        goal = lo + (hi-lo) * (norm if robot.gripper_move["sign"] == 1 else 1-norm)
        mimic = robot.gripper_move["mimic"]
        for index, ctrl in enumerate(controls):
            alpha = (index+1) / (count+1) if index < count else 1.0
            joint = (1-alpha) * current + alpha * target[:6]
            val = float(np.clip((1-alpha) * opening + alpha * goal, lo, hi))
            ctrl[arm] = {"position": joint.tolist()}
            ctrl[grip] = {"position": [val, val*mimic[1] + mimic[2]]}
    return controls


class X5Env:
    """One native dual-X5 environment, with a separate evaluation-only judge."""

    def __init__(self, root=None, *, seed=0, device="cuda:0", kit_args="", fast_reset=False):
        self.root = _checkout(root)
        self._launcher = _launch(self.root, device, kit_args)
        self._task = None
        self._ready = False
        self._fast_reset = fast_reset
        self.steps = 0
        self.done = False
        try:
            task = _task_class()
            from env.observation_manager.obs_manager import ObsManager
            from env.seed_manager.seed_manager import SeedManager

            class Pickup(task):
                def _post_setup_scene(self, sim):
                    super()._post_setup_scene(sim)
                    self.obs_manager.initialize(self)

            cfg = _config(self.root, seed)
            env = self._task = Pickup(cfg, self._launcher.app)
            env.eval_cfg = cfg.eval_cfg
            env.task_name = TASK
            env.scene_manager.layout_manager.replay = True
            env.seed_manager = SeedManager(cfg.eval_cfg)
            env.seed_manager.init_eval()
            env.obs_manager = ObsManager(
                obs_config=cfg.eval_cfg.observation,
                num_envs=1,
                dt=env.dt,
                task_name=TASK,
                description_cfg=cfg.eval_cfg.get("description", {}),
                seeds_per_env=env.env_seed_list,
            )
            self.step_limit = int(env.step_lim)
            self._substeps = int(env.obs_manager.collect_interval)
        except BaseException:
            import traceback
            traceback.print_exc()
            self.close()
            raise

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        self.close()

    def reset(self, layout=7, *, initial_renders=0):
        """Load one official saved layout and return its initial policy observation."""
        env = self._task
        def trace(stage):
            if os.environ.get("X5_RESET_TRACE") == "1":
                print("[X5 reset]", stage, flush=True)

        if env is None:
            raise RuntimeError("X5Env is closed")
        self._ready = False
        self.steps, self.done = 0, False
        layout = int(layout)
        manager = env.scene_manager.layout_manager
        # SeedManager enumerates files by index. A sparse asset download must
        # never silently run a different layout under the requested number.
        matching = [key for key, record in env.seed_manager.seed_info.items()
                    if Path(record["scene_layout"]).stem == f"{TASK}_{layout}"]
        if len(matching) != 1:
            raise FileNotFoundError(f"Missing saved layout {TASK}_{layout}.json")
        saved = env.seed_manager.get_seed_scene_info(matching[0])
        env.success, env.end_flag, env.take_action_cnt = [True], [False], [0]
        env.env_seeds = [layout]
        manager.set_saved_layout(0, saved)
        trace("native reset")
        env.reset(seed=[layout])
        trace("obs reset")
        env.obs_manager.reset()
        for view in env.obs_manager.capture_manager.tiled_cameras:
            view.get_data = partial(_single_camera_rgb, view)
        trace("restore saved poses")
        env.scene_manager.apply_saved_poses(env_idx_list=[0])
        if not manager.layout_valid[0]:
            raise RuntimeError(f"Invalid RoboDojo layout {layout}")
        trace("stability")
        stable, unstable = manager.check_layout_stability(env)
        if not stable or 0 in unstable or not env.success[0]:
            raise RuntimeError(f"Unstable RoboDojo layout {layout}")
        # Keep every settling step. The optional fast path only skips the
        # extra warm-up renders and discarded images of EvalEnv.setup_scene.
        trace("settling")
        if not self._fast_reset:
            for _ in range(10):
                env.render()
        for i in range(200):
            env.sim_step(render=not self._fast_reset)
            if not self._fast_reset and i % 5 == 0:
                env.obs_manager.render_for_capture()
                env.obs_manager.get_obs()
        trace("initial state")
        env.robot_manager.set_origin_endpose()
        env.robot_manager.set_robot_init_state()
        env.reward_manager.init_state()
        env.run_reward()
        self._ready = True
        if initial_renders:
            if initial_renders != 10: raise ValueError("ten fixed boot renders only")
            self._boot_origin=self.render_state()
            for _ in range(initial_renders):env.render()
            after=self.check_render()
            self.boot_check=dict(before=self._boot_origin,after=after,renders=initial_renders)
            trace("boot renders complete")
        trace("capture")
        first=self.observe()
        if initial_renders:self.boot_check["first"]=self.check_render()
        return first

    def render_state(self):
        """Read the same physics clock and 12 real joints plus both jaw positions."""
        env=self._active()
        manager=env.robot_manager
        values=[]
        for side in ("left_arm","right_arm"):
            robot=manager.get_robot_by_arm_name(side)
            values.extend(manager.get_joint(robot,env_idx_list=[0])[0])
            values.append(manager.get_end_effector_real_val(robot,env_idx_list=[0])[0][0])
        q=np.asarray(values,dtype=float)
        context=env.sim.sim
        t=float(context.current_time)
        if q.shape!=(14,) or not np.all(np.isfinite(q)) or not np.isfinite(t):
            raise RuntimeError("invalid physical readings")
        return dict(commands=self.steps,frame=int(context.current_time_step_index),
                    substep=int(env.sim._sim_step_counter),sim_time=t,joints=q.tolist())

    def check_render(self):
        a=self._boot_origin
        b=self.render_state()
        if a["commands"]!=0 or any(a[key]!=b[key] for key in ("commands","frame","substep")) or abs(a["sim_time"]-b["sim_time"])>1e-6:
            raise RuntimeError("render advanced physics clock")
        delta=float(np.max(np.abs(np.subtract(a["joints"],b["joints"]))))
        if delta>1e-6:raise RuntimeError("render changed physical joints")
        return dict(**b,max_joint_delta=delta)

    def _active(self):
        if not self._ready:
            raise RuntimeError("A successful reset is required")
        return self._task

    def calibration(self):
        """Return live camera intrinsics and camera-to-world transforms.

        K follows RoboDojo's square-pixel pinhole convention. K_aperture
        records the independent horizontal and vertical aperture calculation
        from the active Isaac camera, since the vertical aperture in the
        template can disagree with the renderer's pixel aspect ratio.
        """
        manager = self._active().camera_manager
        names = list(manager.camera_names[0])
        result = {}
        for label, name in CAMERAS.items():
            index = names.index(name)
            cam = manager.cameras[0][index]
            width, height = map(int, cam.get_resolution())
            focal = float(cam.get_focal_length())
            ax, ay = float(cam.get_horizontal_aperture()), float(cam.get_vertical_aperture())
            K = manager.get_camera_intrinsics(index, 0)
            K_aperture = [[width*focal/ax, 0., width/2.],
                          [0., height*focal/ay, height/2.], [0., 0., 1.]]
            T = manager.get_camera_extrinsics(index, 0)
            result[label] = dict(
                name=name, resolution=[width, height], K=K.tolist(), K_aperture=K_aperture,
                T_world_usd=T.tolist(), T_world_cv=(T @ np.diag([1., -1., -1., 1.])).tolist(),
            )
        return result

    def observe(self):
        """Current RGB, native joint state and world-oriented EE poses (xyz, wxyz)."""
        env = self._active()
        env.obs_manager.render_for_capture()
        raw = env.obs_manager.get_obs(env_idx_list=[0])[0]
        state = {key: np.asarray(value).copy() for key, value in raw["state"].items()}
        q = _vector(state)
        ee = np.stack([state[f"{side}_ee_pose"] for side in SIDES])
        if ee.shape != (2, 7) or not np.isfinite(ee).all() or not np.isfinite(q).all():
            raise RuntimeError("Invalid X5 proprioception")
        rgb = {}
        for key, camera in CAMERAS.items():
            frame = raw["vision"][camera]["color"]
            if hasattr(frame, "detach"):
                frame = frame.detach().cpu().numpy()
            frame = np.asarray(frame)
            if frame.dtype != np.uint8 or frame.ndim != 3 or frame.shape[2] != 3 or not frame.size:
                raise RuntimeError(f"Invalid RGB frame for {camera}: {frame.shape} {frame.dtype}")
            rgb[key] = frame.copy(order="C")
        return {"q": q, "ee": ee, "state": state, "rgb": rgb, "instruction": raw["instruction"]}

    def step(self, q):
        """Apply one target, a (T,14) chunk, or one native joint action dict.

        Return the number of 25 Hz commands executed. Stop a chunk at the
        native terminal condition. Rendering stays explicit in observe().
        """
        env = self._active()
        manager = env.robot_manager
        queue = manager.control_manager
        start = self.steps
        for row in _trajectory(q):
            if self.done:
                break
            sequence = _interpolate(manager, row, self._substeps)
            env.take_action_cnt[0] += 1
            with env.reward_action_context([0]):
                queue.push([0], [sequence])
                for _ in range(self._substeps):
                    env.step(meta_control_list=queue.pop([0]))
                    env.sim_step(render=False)
                env.reward_manager.step(env_idx_list=[0])
            self.steps += 1
            terminal = self.steps >= self.step_limit or not env.success[0]
            reward = env.reward_manager.get_reward(final_check=terminal, env_idx_list=[0])[0]
            if terminal or reward > 1 - 1e-3:
                env.end_flag[0] = self.done = True
                env.success[0] = bool(reward > 1 - 1e-3)
        return self.steps - start

    def judge(self):
        """Evaluator only. Never pass this result to the policy or controller.

        The reward is the native binary result. Score uses the 0..100 task
        scale. Heights are current differences from RewardManager.init_state().
        """
        env = self._active()
        rewards = env.reward_manager
        reward = float(rewards.get_reward(final_check=True, env_idx_list=[0])[0])
        success = reward > 1 - 1e-3
        score = 100.0 if success else float(rewards.get_score(reward_lst=[reward])[0])
        manager = env.scene_manager.layout_manager
        target = manager.get_instance_name(env_idx=0, label="target")
        dz = {}
        for name, initial in rewards.func_parser.pre_state[0].items():
            pos, _ = manager.get_instance_pose(env_idx=0, inst_name=name)
            if hasattr(pos, "detach"):
                pos = pos.detach().cpu().numpy()
            z = float(np.asarray(pos).reshape(-1)[2])
            if not np.isfinite(z):
                raise RuntimeError("Non-finite object height during evaluation")
            dz[name] = z - float(initial["pose"][2])
        return {"score": score, "success": success, "reward": reward, "steps": self.steps,
                "height_delta_m": dz[target], "object_dz_m": dz}

    def close(self):
        """Close the native environment before stopping Kit. Repeated calls are safe."""
        self._ready = False
        env, self._task = self._task, None
        launcher, self._launcher = self._launcher, None
        try:
            if env is not None and env.sim is not None:
                env.close()
        finally:
            if launcher is not None:
                launcher.app.close()
