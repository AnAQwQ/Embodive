"""Command-line entry point for a checkout of Embodive."""
import argparse
import json
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(prog="python -m embodive", description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("replay", help="replay three recorded decisions offline")
    serve = commands.add_parser("serve", help="open the loopback demo and reports")
    serve.add_argument("--port", type=int, default=18775)
    commands.add_parser("verify", help="check the experiments and grasp recovery records")
    timing = commands.add_parser("timing", help="report archived timings without a simulator")
    timing.add_argument("--json", action="store_true", help="include full precision and file hashes")
    timing.add_argument("--evidence", type=Path, help="use another archive directory")
    lab = commands.add_parser("prepare-lab", help="copy historical scripts to a new lab workspace")
    lab.add_argument("directory", type=Path)
    args = parser.parse_args()

    if args.command == "replay":
        from .agent_api import describe, replay
        print(json.dumps(dict(capabilities=describe(), recorded_handoffs=replay()), indent=2))
    elif args.command == "serve":
        from .server import create_server
        with create_server(port=args.port) as httpd:
            print(f"Simulation only · http://127.0.0.1:{httpd.server_port}/", flush=True)
            httpd.serve_forever()
    elif args.command == "verify":
        from tools import verify, verify_recovery, timing_report
        verify.main()
        verify_recovery.verify_recovery()
        timing_report.report()
        print("Timing records verified.")
    elif args.command == "timing":
        from tools.timing_report import EVIDENCE, markdown, report
        data = report(args.evidence or EVIDENCE)
        print(json.dumps(data, indent=2, allow_nan=False) if args.json else markdown(data))
    elif args.command == "prepare-lab":
        from tools.prepare_lab import prepare
        print(prepare(args.directory))


if __name__ == "__main__":
    main()
