"""Direct MCAP inspection, verification and source queries."""
import argparse
import json
import os
from pathlib import Path
import stat
import sys

from .query import query
from .reader import Capture
from .scanner import Scanner
from .verify import verify

OPERATIONS = ("inspect", "verify", "query", "source-message", "records", "activity")


def latest_capture(project_root=None):
    root = Path(project_root or os.environ.get("R2B4_ROOT") or Path(__file__).resolve().parents[2])
    directory = root.expanduser().resolve() / "runtime" / "captures"
    candidates = []
    for path in directory.glob("*.mcap"):
        try:
            info = path.lstat()
        except FileNotFoundError:
            continue
        if stat.S_ISREG(info.st_mode):
            candidates.append((info.st_mtime_ns, path.name, path))
    if not candidates:
        raise ValueError(f"no finalized MCAP capture found under {directory}; provide an explicit MCAP input")
    return max(candidates)[2]


def parser(operation=None):
    operation = operation or "inspect"
    result = argparse.ArgumentParser(prog="r mcap " + operation,
                                     description="Read the original MCAP; no intermediate evidence bundle.")
    result.add_argument("source", nargs="?", default="latest")
    if operation == "query":
        for name in ("topic", "message-id", "layer", "sensor", "field"):
            result.add_argument("--" + name)
        for name in ("tick-id", "channel", "sequence", "source-offset", "start-ns", "end-ns"):
            result.add_argument("--" + name, type=int)
        result.add_argument("--limit", type=int, default=100)
        result.add_argument("--select-field", dest="select_fields", action="append")
        result.add_argument("--no-raw", dest="include_raw", action="store_false")
        result.add_argument("--after-message-id")
    elif operation == "source-message":
        result.add_argument("message_id")
    elif operation == "records":
        result.add_argument("--kind", choices=("records", "channels", "schemas", "metadata", "chunk_checks", "corrupt_ranges"))
    elif operation == "activity":
        result.add_argument("--run-id")
        result.add_argument("--output", required=True, help="New directory for the offline HTML and JSON review")
    elif operation not in ("inspect", "verify"):
        raise ValueError(f"unknown MCAP operation: {operation}")
    return result


def main(argv=None, *, project_root=None):
    args = list(sys.argv[1:] if argv is None else argv)
    operation = args.pop(0) if args and args[0] in OPERATIONS else "inspect"
    values = vars(parser(operation).parse_args(args))
    source = values.pop("source")
    try:
        if source == "latest":
            source = latest_capture(project_root)
            print("mcap input: " + str(source), file=sys.stderr)
        def emit(value):
            print(json.dumps(value, sort_keys=True, ensure_ascii=True, allow_nan=False))
        if operation == "activity":
            from .activity import export
            emit(export(source, values["output"], values.get("run_id")))
        elif operation == "query":
            for row in query(source, **values):
                emit(row)
        elif operation == "records":
            capture = Capture.open(source)
            kind = values.get("kind")
            Scanner(capture.root, on_record=lambda name, row: emit({"kind": name, **row})
                    if kind is None or name == kind else None).scan()
            capture._check_source()
        else:
            capture = Capture.open(source)
            emit(verify(capture) if operation == "verify" else
                 capture.source_message(values["message_id"]) if operation == "source-message" else capture.inspect())
        return 0
    except KeyboardInterrupt:
        return 130
    except (OSError, ValueError, RuntimeError, KeyError) as exc:
        print(json.dumps({"status": "FAILED", "error": str(exc)}), file=sys.stderr)
        return 1
