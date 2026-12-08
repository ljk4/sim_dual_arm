"""Archive a time-bounded offline failure slice, referencing but not copying originals."""

from __future__ import annotations

import argparse
import json
from collections.abc import Iterable, Mapping
from pathlib import Path

from robot_contracts.io import sha256_file, write_json_atomic
from robot_contracts.project_paths import SEGMENT_PATTERN, debug_root

ORIGINS = ("recorded_episode", "synthetic_mcap", "deterministic_fake")
TIMELINES = ("backend_time_ns", "monotonic_ns")


def _ns(value: object, name: str) -> int:
    if type(value) is not int or value < 0:
        raise ValueError(f"{name} must be a nonnegative integer number of nanoseconds")
    return value


def write_failure_slice(
    output_root: Path,
    scenario: str,
    slice_id: str,
    *,
    origin: str,
    test_only: bool,
    reason: str,
    timestamp_field: str,
    anchor_ns: int,
    before_ns: int,
    after_ns: int,
    records: Iterable[Mapping],
    originals: Iterable[Path],
    context: Mapping | None = None,
) -> Path:
    """Preserve supplied events, in timestamp order, on one explicitly named clock."""
    if not SEGMENT_PATTERN.fullmatch(slice_id) or ".." in slice_id:
        raise ValueError("invalid slice id")
    if origin not in ORIGINS or type(test_only) is not bool:
        raise ValueError("invalid origin or test_only flag")
    if origin != "recorded_episode" and not test_only:
        raise ValueError("synthetic and fake inputs must be test_only")
    if timestamp_field not in TIMELINES:
        raise ValueError("select one supported timestamp field")
    if not isinstance(reason, str) or not reason.strip():
        raise ValueError("failure reason is required")

    anchor = _ns(anchor_ns, "anchor_ns")
    before = _ns(before_ns, "before_ns")
    after = _ns(after_ns, "after_ns")
    start, end = max(0, anchor - before), anchor + after
    selected = []
    supplied = 0
    for record in records:
        if not isinstance(record, Mapping):
            raise ValueError("every record must be an object")
        timestamp = _ns(record.get(timestamp_field), timestamp_field)
        supplied += 1
        if start <= timestamp <= end:
            selected.append(dict(record))
    if not selected:
        raise ValueError("no evidence in the requested window")
    selected.sort(key=lambda record: record[timestamp_field])

    base = Path(output_root).resolve()
    root = debug_root(base, scenario)
    directory = root / slice_id
    if directory.resolve() != directory:
        raise ValueError("archive destination must not pass through symlinks")
    if directory.exists():
        raise FileExistsError(f"slice already exists: {directory}")

    original_paths = sorted({Path(path).resolve(strict=True) for path in originals})
    if not original_paths or not all(path.is_file() for path in original_paths):
        raise ValueError("explicit original files are required")
    evidence = [
        {"path": str(path), "sha256": sha256_file(path), "bytes": path.stat().st_size}
        for path in original_paths
    ]
    report = {
        "format": "offline_failure_slice_v1",
        "scenario": scenario,
        "origin": origin,
        "test_only": test_only,
        "reason": reason,
        "timestamp_field": timestamp_field,
        "anchor_ns": anchor,
        "window": {"start_ns": start, "end_ns": end, "inclusive": True},
        "supplied_record_count": supplied,
        "selected_record_count": len(selected),
        "originals": evidence,
        "context": dict(context or {}),
        "records": selected,
    }
    # Claim a unique directory without ever replacing another slice or an input.
    directory.mkdir(parents=True, exist_ok=False)
    path = directory / "failure_slice.json"
    try:
        write_json_atomic(path, report)
    except Exception:
        directory.rmdir()
        raise
    return path


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", required=True, type=Path)
    parser.add_argument("--scenario", required=True, help="robot/backend/task")
    parser.add_argument("--slice-id", required=True)
    parser.add_argument("--origin", required=True, choices=ORIGINS)
    parser.add_argument("--test-only", action="store_true")
    parser.add_argument("--reason", required=True)
    parser.add_argument("--timestamp-field", required=True, choices=TIMELINES)
    parser.add_argument("--anchor-ns", required=True, type=int)
    parser.add_argument("--before-ns", required=True, type=int)
    parser.add_argument("--after-ns", required=True, type=int)
    parser.add_argument("--report", required=True, type=Path, help="JSON array or report object")
    parser.add_argument("--records-key", help="top-level key for records within a report object")
    parser.add_argument(
        "--context-key", default=[], action="append", help="copy selected report metadata verbatim"
    )
    parser.add_argument("--original", default=[], action="append", type=Path)
    args = parser.parse_args(argv)
    try:
        document = json.loads(args.report.read_text(encoding="utf-8"))
        records = document
        if args.records_key:
            if not isinstance(document, dict):
                raise ValueError("--records-key requires a report object")
            records = document.get(args.records_key)
        context = {}
        for key in args.context_key:
            if not isinstance(document, dict) or key not in document:
                raise ValueError(f"missing report context key {key!r}")
            if key == args.records_key:
                raise ValueError("do not copy all records into the archive context")
            context[key] = document[key]
        if not isinstance(records, list):
            raise ValueError("report records must be an array")
        if isinstance(document, dict) and document.get("test_only") is True and not args.test_only:
            raise ValueError("declared test-only report cannot be archived as non-test")
        path = write_failure_slice(
            args.output_root,
            args.scenario,
            args.slice_id,
            origin=args.origin,
            test_only=args.test_only,
            reason=args.reason,
            timestamp_field=args.timestamp_field,
            anchor_ns=args.anchor_ns,
            before_ns=args.before_ns,
            after_ns=args.after_ns,
            records=records,
            originals=[args.report, *args.original],
            context=context,
        )
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(path)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
