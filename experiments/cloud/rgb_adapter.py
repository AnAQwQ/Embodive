#!/usr/bin/python3 -I
"""Supply only the Embodive synthetic RGB source to Freefall's native media worker."""
import hashlib
from pathlib import Path
import subprocess
import sys
import time

def main():
    worker = Path(__file__).resolve().parent.parent / 'bin' / 'freefall-rtc'
    proc = subprocess.Popen([str(worker)], stdin=subprocess.PIPE)
    src, writer = sys.stdin.buffer, proc.stdin
    sent = None
    try:
        while True:
            prefix = src.read(4)
            if not prefix:
                break
            n = int.from_bytes(prefix, 'big')
            if not 1 <= n <= 24*1024*1024:
                raise ValueError("size")
            packet = src.read(n)
            if len(packet) != n:
                raise ValueError("short")
            if packet.startswith((b'\x00FFR', b'\x00FFK', b'\xff\xd8')):
                path = Path("scene.rgb")
                version = path.stat().st_mtime_ns
                if version != sent:
                    rgb = path.read_bytes()
                    if len(rgb) != 1280*720*3:
                        raise ValueError("frame")
                    packet = b'\x00FFR\x01\x00\x00\x00'+(1280).to_bytes(4,'big')+(720).to_bytes(4,'big')+rgb
                    sent = version
                    new_digest=hashlib.sha256(rgb).hexdigest()
                else:
                    packet = b'\x00FFK'
            elif not packet.startswith(b'{'):
                raise ValueError("unrecognized media")
            writer.write(len(packet).to_bytes(4,'big') + packet)
            writer.flush()
            if packet.startswith(b'\x00FFR'):
                with open("sent.log","a") as fp:
                    print(time.time(),new_digest,file=fp)
    finally:
        try:
            writer.close()
            proc.wait(timeout=4)
        except (BrokenPipeError, subprocess.TimeoutExpired):
            proc.kill()
            proc.wait()

if __name__ == "__main__":
    main()
