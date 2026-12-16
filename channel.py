"""Narrow, streaming boundary between synthetic media and the local controller."""
from __future__ import annotations

import json
import math


class FirstText:
    """Latch only the first completed text action after a session has been created.

    Empty/malformed decisions consume the trial too. This object never retains
    control messages, account fields or signaling payloads.
    """
    def __init__(self):
        self.connected = False
        self.sealed = False
        self.consumed = 0

    def feed(self, row, *, expected, sent):
        if self.sealed or not isinstance(row, dict) or row.get("dir") != "in":
            return None
        event = row.get("event")
        if not isinstance(event, dict):
            return None
        if event.get("type") == "session.created":
            self.connected = True
            return None
        if event.get("type") != "computer.commands" or not self.connected:
            return None
        updates = event.get("updates", [])
        if not isinstance(updates, list):
            return None
        for u in updates:
            if not isinstance(u, dict) or u.get("op") != "ready":
                continue
            c = u.get("command")
            if not isinstance(c, dict) or c.get("type") != "computer.text":
                continue
            self.sealed = True
            ts = row.get("ts")
            if not sent or type(ts) not in (float, int) or not math.isfinite(ts):
                return (None, None)
            if sent[1] != expected or not 0 <= ts - sent[0] <= 25:
                return (None, None)
            return (c.get("text"), ts)
        return None

    def poll(self, trace, *, expected, sent):
        if self.sealed or not trace.is_file():
            return None
        with trace.open("rb") as f:
            f.seek(self.consumed)
            for line in f:
                if not line.endswith(b"\n"):
                    return None
                self.consumed += len(line)
                try:
                    row=json.loads(line)
                except (ValueError,UnicodeError):
                    self.sealed=True
                    return (None,None)
                result=self.feed(row,expected=expected,sent=sent)
                if self.sealed:
                    return result
        return None
