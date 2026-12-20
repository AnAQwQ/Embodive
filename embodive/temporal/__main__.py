"""Run a camera-free three-object example with the same public binding API."""
import json
from math import cos, pi, sin

from . import Blocked, Frame, Goal, History, Session


def sequence(covered):
    """Three metric detections. The left two objects exchange places over two seconds."""
    for tick in range(43):
        t = tick * .05
        if covered and 0 < tick < 40:
            yield Frame(t, ((.20, .05),), hidden_to=.02)
        else:
            phase = pi * min(tick, 40) / 40
            x, y = .08 * cos(phase), .08 * sin(phase)
            pair = sorted(((-.09 - x, .06 - y), (-.09 + x, .06 + y)))
            yield Frame(t, tuple(pair) + ((.20, .05),))


def run(covered):
    history = History()
    # The two synthetic interpreters answer the same observation stream at different times.
    jobs = {}
    now = [0.]
    sessions = {k: Session(clock=lambda: now[0]) for k in ("KEEP", "RETRY")}
    for tick, frame in enumerate(sequence(covered)):
        now[0] = frame.at
        if tick == 35:
            jobs = {rule: (s, s.begin(rule + " LEFT BLUE", ttl=2.))
                    for rule, s in sessions.items()}
        history.observe(frame)
        if tick == 40:
            history.bind_retry(frame.at)
        for session in sessions.values():
            session.receive_frame(frame, retry=tick == 40)
        if tick in (38, 42):
            name = "KEEP" if tick == 38 else "RETRY"
            session, ticket = jobs[name]
            session.answer(ticket, ticket.text)
    ranks = ("left", "middle", "right")
    result = {}
    for name in ("KEEP", "RETRY", "OTHER", "FIRST_OTHER", "ANY"):
        safe = history.resolve(Goal(name), frame.at)
        result[name] = {"allowed": [ranks[k] for k in safe]}
        if name in jobs:
            session, _ = jobs[name]
            try:
                token = session.propose(frame.at, parked=True)
                result[name]["decision"] = ranks[token.rank]
            except Blocked as exc:
                result[name]["decision"] = "hold"
                result[name]["reason"] = str(exc)
    return result


def main():
    print(json.dumps({"source": "synthetic centroids, prescribed replies, no motion",
                      "visible_swap": run(False), "covered_swap": run(True)}, indent=2))


if __name__ == "__main__":
    main()
