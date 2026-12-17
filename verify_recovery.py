"""Audit archived G1 recovery trials and recompute RGB estimates offline.

Contact fractions and command hashes come from the archived logs. The full
240 Hz simulation traces remain on the server.
"""
import hashlib
import json
import math
from pathlib import Path
import re

from PIL import Image

if __package__:
    from .g1_bins import bind
    from .g1_relocate import locate
else:
    from g1_bins import bind
    from g1_relocate import locate


ROOT = Path(__file__).resolve().parent
E = ROOT / "evidence"
HZ = 240
PROTOCOL = {
    "dev1": "717f2aa1d1fa63ba64c609c5dd0b67f2ceadb8b7e22bf8d5a367aae865dea25a",
    "dev2": "f4b860d50b0eaf22a3b952375071f692d2b5292b7acbb52d60121c357ebd6b2e",
    "eval1": "5b449eba1a60295a75e1bba3be79993456b3ae74e75e0fe54dedb759b5e17fd5",
}
RESULTS = {
    "dev1": "82cb6c01f22d916e93bf512d7c6cc88b331a9ad000202dc0969f296a727f6077",
    "dev2": "91d0f33a5c748976b904dceb1cc3582c3765db622addd6e6575745dc888f6e49",
    "eval1": "91eaf5b80770c497afab3cdafcaa22b666156759710b8af493ddad88bc590d4e",
}
# The original dev1 protocol above pins exactly these two historical files
# from 7fee20b. All other files must still match the working tree.
OLD = {"g1_recover.py", "recovery_suite.py"}
PROBE = ("measured_pick", "bilateral_steps", "longest_bilateral_lift_s",
         "max_lift_mm", "held_to_bin", "over_bin_bilateral_fraction")


def check(ok, message):
    if not ok:
        raise ValueError(message)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def read(path):
    data = json.loads(path.read_bytes())
    json.dumps(data, allow_nan=False)
    return data


def digest(value):
    return isinstance(value, str) and re.fullmatch("[0-9a-f]{64}", value)


def photo(path, key, first, old):
    check(sha(path) == first["frame_sha256"], f"{path}: image digest")
    with Image.open(path) as image:
        check(image.format == "JPEG" and image.size == (960, 540), f"{path}: camera format")
        try:
            xy = locate(image.convert("RGB"), key)
        except ValueError:
            check("reject" in first and "estimate_record" not in first and "estimate" not in first,
                  f"{path}: estimate does not reproduce")
            return "localization failed"
    error = math.dist(xy, first["measured_xy"]) * 1000
    record = first.get("estimate_record")
    if record is None:
        check("reject" in first and "estimate" not in first, f"{path}: missing estimate")
        return "no estimate logged" if not old else f"offline only {error:.3f} mm"
    check(record["frame"] == first["frame_sha256"] and math.dist(xy, record["xy"]) <= 1e-6,
          f"{path}: RGB estimate")
    if "estimate" in first:
        check(first["estimate"] == record["xy"] and first["vision_s"] == record["vision_s"]
              and digest(first["update_sha256"]) and abs(error - first["residual_mm"]) <= .001,
              f"{path}: retry binding or residual")
    else:
        check("reject" in first, f"{path}: missing plan rejection")
        return f"no plan, RGB error {error:.3f} mm"
    return f"{error:.3f} mm"


def attempts(events, start, mode, image, key, old):
    check(1 <= len(events) <= 2, f"{key}: attempt cap")
    first = events[0]
    for n, e in enumerate(events):
        check(e["attempt"] == n and e["start"] == start and start + 48 <= e["check"] < e["stop"]
              and digest(e["commands"]), f"{key}: attempt order or command digest")
        b, length = e["bilateral"], e["stop"] - start
        longest = e["longest_bilateral_lift_s"] * HZ
        check(0 <= b <= 1 and abs(b*48 - round(b*48)) < 1e-8 and e["transfer"] is (b >= .5),
              f"{key}: contact gate")
        check(abs(longest - round(longest)) < 1e-8 and 0 <= round(longest) <= e["bilateral_steps"] <= length
              and e["bilateral_steps"] >= round(b*48) and (not longest or e["max_lift_mm"] > 50)
              and e["measured_pick"] is (round(longest) >= 72), f"{key}: lift duration")
        frac = e["over_bin_bilateral_fraction"]
        check(0 <= frac <= 1 and (e["transfer"] or frac == 0)
              and (not e["held_to_bin"] or frac >= .6), f"{key}: contact at bin")
        if n or e["transfer"]:
            check(not {"frame_sha256", "reject", "estimate", "estimate_record"} & e.keys(),
                  f"{key}: retry outside trigger")
        start = e["stop"]
    retry = len(events) == 2
    check(retry == (not first["transfer"] and "reject" not in first), f"{key}: unexplained retry count")
    if not first["transfer"] and first.get("reject") != "not_clear":
        check(first["home_error_m"] <= .015 and first["touch"] is False and first["gap_m"] > 0,
              f"{key}: unready gripper")
    has_frame = "frame_sha256" in first
    check(image.is_file() == has_frame and (mode == "rgb" or not has_frame), f"{image}: frame mismatch")
    detail = photo(image, key, first, old) if has_frame else ""
    if retry:
        same = first["commands"] == events[1]["commands"]
        check(same if mode == "repeat" else has_frame and "estimate" in first and not same,
              f"{key}: retry command mismatch")
    status = "no trigger" if first["transfer"] else ("retried" if retry else "rejected")
    return start, f"{status} {detail}".strip()


def episode(folder, entry, trial, plan, mode, old):
    name = entry["name"]
    file = folder / f"{name}.json"
    check(sha(file) == entry["sha256"], f"{file}: record digest")
    r = read(file)
    check("abort" not in r and r["mode"] == mode and r["target"] == trial["target"]
          and r["semantic"] is True and type(r["home"]) is bool
          and digest(r["trace"]) and digest(r["summary"]), f"{file}: incomplete evidence")
    check(set(r["initial"]) == set(r["attempts"]) == set(r["items"]) == set(plan["ids"]),
          f"{file}: missing block")
    start, count, commands = HZ, 0, {}
    target = ""
    for job in plan["jobs"]:
        k = job["id"]
        xy = job["source"]
        if k == trial["target"]:
            xy = [xy[0] + trial["dx_mm"]/1000, xy[1] + trial["dy_mm"]/1000]
        check(math.dist(r["initial"][k], [*xy, .767]) <= .001, f"{file}: reset {k}")
        log = r["attempts"][k]
        start, status = attempts(log, start, mode, folder / f"{name}_{k}.jpg", k, old)
        if k == trial["target"]:
            target = status
        commands[k] = log[0]["commands"]
        item, last = r["items"][k], log[-1]
        check(item["arm"] == job["arm"] and item["requested_bin"] == job["bin"]
              and item["verify_bilateral_fraction"] == last["bilateral"]
              and item["transfer_dispatched"] is last["transfer"]
              and all(item[p] == last[p] for p in PROBE), f"{file}: final attempt {k}")
        placed = item["landed_bin"] == job["bin"] and all(item[p] is True for p in ("released", "on_floor", "stable"))
        carried = placed and last["measured_pick"] and last["held_to_bin"]
        check(item["placed"] is placed and item["transported"] is carried, f"{file}: scoring {k}")
        count += int(carried)
    success = count == 4 and r["home"] is True and r["semantic"] is True
    check(start + HZ == r["steps"] and r["transported"] == count
          and entry["success"] is r["success"] is success, f"{file}: episode score or clock")
    total = sum(map(len, r["attempts"].values()))
    print(f"{folder.name}/{name}  transported={count}/4  success={success}  "
          f"attempts={total}  target {r['target']} {target}")
    return r, commands


def suite(tag):
    folder = E / ("recovery_" + tag)
    protocol = folder / "protocol.json"
    report = read(folder / "results.json")
    check(report["protocol"] == sha(protocol) == PROTOCOL[tag], f"{tag}: protocol changed")
    reg = read(protocol)
    for name, expected in reg["code"].items():
        if tag != "dev1" or name not in OLD:
            check(sha(ROOT / name) == expected, f"{tag}: source changed {name}")
    names = [f"{i}_{m}" for i, t in enumerate(reg["trials"]) for m in t["order"]]
    check([e["name"] for e in report["rows"]] == names, f"{tag}: missing or reordered trial")
    entries = iter(report["rows"])
    records = {}
    for i, t in enumerate(reg["trials"]):
        source = E / ("live_g1_color_" + t["rule"])
        plan = bind(source)
        check(plan["source_summary_sha256"] == t["source_sha256"] and plan["decision"] == t["decision"],
              f"{tag}: changed decision")
        expected = read(source / "precommit.json")["expected"]
        check(all(sorted(g) == sorted(expected[b]) for b, g in zip(plan["labels"], t["decision"].split("|"))),
              f"{tag}: wrong semantic assignment")
        for mode in t["order"]:
            records[i, mode] = episode(folder, next(entries), t, plan, mode, tag == "dev1")
    check(sha(folder / "results.json") == RESULTS[tag], f"{tag}: archived result index changed")
    return reg["code"], records


def pair(a, b):
    check(a[1] == b[1] and a[0]["initial"] == b[0]["initial"],
          "paired resets or first-attempt commands differ")


def verify_recovery():
    _, dev1 = suite("dev1")
    code, dev2 = suite("dev2")
    pair(dev1[0, "rgb"], dev2[0, "rgb"])
    frozen, records = suite("eval1")
    check(code == frozen, "development and evaluation code differ")
    for i in (0, 1):
        pair(records[i, "repeat"], records[i, "rgb"])
    scores = {}
    for mode in ("repeat", "rgb"):
        rows = [records[i, mode][0] for i in (0, 1)]
        full = sum(r["success"] for r in rows)
        moved = sum(r["transported"] for r in rows)
        scores[mode] = dict(complete=full, transported=moved)
        print(f"eval1 {mode}  episodes={full}/2  transported={moved}/8")
    return scores


if __name__ == "__main__":
    verify_recovery()
