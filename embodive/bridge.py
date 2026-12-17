"""Session boundary for one browser-controlled, synthetic table."""
import secrets
import threading
import time

from .motion import BINS, Interrupt, Controller
from .table import Table, compile_moves

NAMES = dict(L="左篮", M="中篮", R="右篮")


class Invalid(ValueError):
    pass


def decode(data, frame):
    if type(data) is not dict or type(data.get("action")) is not str:
        raise Invalid("指令格式错误")
    name = data["action"]
    extras = {"place": {"bin", "object_id"}, "plan": {"groups"},
              "home": set(), "stop": set(), "reset": set(), "observe": set()}
    if name not in extras or data.keys() != extras[name] | {"run_id", "revision", "action"}:
        raise Invalid("只接受指定的机器人任务和参数")
    uids = {o.uid for o in frame.tracks}
    if name == "place":
        a, b = data["object_id"], data["bin"]
        if type(a) is not str or a not in uids or type(b) is not str or b not in BINS:
            raise Invalid("物体编号或目标篮错误")
        return [(a, b)]
    if name == "plan":
        groups = data["groups"]
        if (type(groups) is not list or len(groups) != 3
                or not all(type(g) is list and 1 <= len(g) <= 2 for g in groups)):
            raise Invalid("请按左中右填写三组，每组一至两件")
        pairs = [(uid, tag) for g, tag in zip(groups, BINS) for uid in g]
        if (len(pairs) != len(uids) or not all(type(uid) is str for uid, _ in pairs)
                or {uid for uid, _ in pairs} != uids):
            raise Invalid("本轮所有编号必须各出现一次")
        return pairs
    return []


class Session:
    def __init__(self, seed=0, interval=.028, policy=None):
        self.lock = threading.RLock()
        self.token = secrets.token_urlsafe(24)
        self.seed, self.interval, self.policy = seed, interval, policy
        self.revision = self.epoch = 0
        self._reset()

    def _reset(self):
        self.epoch += 1
        self.run_id = secrets.token_hex(10)
        self.phase = "ready"
        self.table = Table(self.seed)
        self.events = []
        self.controller = Controller(self.table, self.policy)
        self.note("同类放同篮，三类分装，最后双臂归位。")

    def note(self, msg):
        self.message = msg
        self.events.append(msg)
        self.events = self.events[-16:]
        self.revision += 1

    def state(self, views=True):
        with self.lock:
            obs = self.table.observe()
            objs = [dict(id=t.uid, label="物件 " + t.uid, bin=t.basket) for t in obs.tracks]
            out = dict(run_id=self.run_id, revision=self.revision, phase=self.phase,
                       message=self.message, placed=sum(bool(o["bin"]) for o in objs),
                       token=self.token, objects=objs, events=list(self.events))
            snapshot = self.table.snapshot()
        if views:
            from .draw import render
            out["views"] = render(*snapshot)
        return out

    def submit(self, data, synchronous=False):
        with self.lock:
            frame = self.table.observe()
            assignments = decode(data, frame)
            action = data["action"]
            if data["run_id"] != self.run_id or type(data["revision"]) is not int:
                raise Invalid("场景已切换，请重新观察")
            if action == "stop":
                self.epoch += 1
                self.phase = "stopped"
                self.note("模拟已停止，剩余动作已撤销。复位后重试。")
                return
            if data["revision"] != self.revision:
                raise Invalid("画面已更新，拒绝重复或过期指令")
            if self.phase == "moving":
                raise Invalid("动作执行中")
            if action == "reset":
                self._reset()
                return
            if action == "observe":
                self.note("已重新观察" + ("，需复位才能继续" if self.phase == "stopped" else ""))
                return
            if self.phase == "stopped":
                raise Invalid("停止状态，请先复位")
            try:
                tasks = compile_moves(frame, assignments)
            except Interrupt as ex:
                raise Invalid(str(ex)) from ex
            if action == "place" and not tasks:
                raise Invalid("该物品已在目标篮")
            self.epoch += 1
            generation = self.epoch
            self.phase = "moving"
            self.note(f"已接受 {len(tasks)} 次抓放" if tasks else "正在归位")
            it = self._perform(self.controller, tasks, action != "place")
        if synchronous:
            self._run(generation, it)
        else:
            threading.Thread(target=self._run, args=(generation, it), daemon=True).start()

    def _perform(self, ctrl, tasks, do_home):
        for uid, dest in tasks:
            for stage in ctrl.place(uid, dest):
                yield f"{uid} → {NAMES[dest]} · {stage}"
            self.note(f"{uid} 已放入{NAMES[dest]}并复核")
        if do_home:
            yield from ctrl.home()
        correct, done = self.table.judge()
        self.phase = "complete" if done else "ready"
        if done:
            self.note("三类已分好，双臂已归位。模拟完成。")
        elif correct == 3:
            self.note("三类已分好，请执行归位")
        elif all(t.basket for t in self.table.observe().tracks):
            self.note("物件已入篮，分类仍有误，请核对后改放")
        else:
            self.note("等待下一步操作")

    def _run(self, epoch, iterator):
        while True:
            # One synchronous simulator tick per lock. No network/model call in this fixture.
            with self.lock:
                if epoch != self.epoch:
                    return
                try:
                    self.message = next(iterator)
                    self.revision += 1
                except StopIteration:
                    return
                except Interrupt as e:
                    self.phase = "stopped" if self.table.holding else "ready"
                    self.note(str(e))
                    return
                except Exception:
                    self.phase = "stopped"
                    self.note("模拟器异常，动作已取消")
                    raise
            if self.interval:
                time.sleep(self.interval)
