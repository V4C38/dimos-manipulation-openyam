"""Report whole pick-and-place cycles and separate commanded arm trajectory time."""

import argparse
from datetime import datetime
import json
from pathlib import Path
import re
from statistics import median

TRAJECTORY = re.compile(r"^Executing trajectory .*duration=([0-9.]+)s$")


def read(path):
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def union_duration(intervals):
    end = total = 0.0
    for start, finish in sorted(intervals):
        total += max(0.0, finish - max(start, end))
        end = max(end, finish)
    return total


def measure(attempt):
    control = read(attempt / "control.jsonl")
    backend = read(attempt / "backend.jsonl")
    preview = next((e for e in control if e.get("action") == "preview"), None)
    payload = next((e for e in control if preview and e["type"] == "motion_preview"
                    and e.get("advisory") and e.get("task_id") == preview["request_id"]), None)
    execute = next((e for e in control if e.get("action") == "execute"), None)
    accepted = next((e for e in control if execute and e["type"] == "spatial_intent_result"
                     and e.get("request_id") == execute["request_id"] and e.get("task_id")), None)
    task_id = accepted["task_id"] if accepted else None
    terminal = next((e for e in control if task_id and e["type"] == "spatial_task"
                     and e.get("task_id") == task_id and e.get("outcome")), None)
    start = execute["at"] / 1000 if execute else None
    end = terminal["at"] / 1000 if terminal else None
    intervals = []
    if start is not None and end is not None:
        for event in backend:
            match = TRAJECTORY.match(event.get("event", ""))
            if not match:
                continue
            stamp = datetime.fromisoformat(event["timestamp"]).timestamp()
            if start <= stamp < end:
                intervals.append((stamp, min(end, stamp + float(match[1]))))
    commanded = union_duration(intervals) if intervals else None
    return {
        "attempt": attempt.name,
        "outcome": terminal["outcome"] if terminal else "incomplete",
        "preview_compute_s": (payload["at"] - preview["at"]) / 1000 if payload else None,
        "execute_to_first_motion_s": min(a for a, _ in intervals) - start if intervals else None,
        "execute_to_terminal_s": end - start if end is not None else None,
        "commanded_motion_s": commanded,
        "execute_wait_s": end - start - commanded if commanded is not None else None,
    }


def measure_cycles(batch):
    checkpoint = batch / "summary.json"
    if not checkpoint.is_file():
        return None
    results = json.loads(checkpoint.read_text()).get("results", [])
    by_id = {}
    events = batch / "batch.jsonl"
    if events.is_file():
        for event in read(events):
            if attempt_id := event.get("attempt_id"):
                by_id.setdefault(attempt_id, []).append(event)
    cycles = []
    for result in results:
        if result["outcome"] not in {"completed", "failed", "rejected", "previewed"}:
            continue
        duration = result.get("cycle_s")
        if duration is None:
            # Archived physical runs predate the explicit cycle receipt.
            records = by_id.get(result["id"], [])
            start = next((record["at"] for record in records if record["type"] == "bench-test"), None)
            end = next((
                record["at"] for record in reversed(records) if record["type"] == "thermal-check"
            ), None)
            if start is None or end is None:
                continue
            duration = (end - start) / 1000
        cycles.append({
            "id": result["id"],
            "cycle_s": duration,
            "verified": bool((result.get("placement") or {}).get("verified")),
        })
    if not cycles:
        return None
    verified = [cycle["cycle_s"] for cycle in cycles if cycle["verified"]]
    return {
        "batch": str(batch),
        "count": len(cycles),
        "verified_count": len(verified),
        "median_cycle_s": median(cycle["cycle_s"] for cycle in cycles),
        "median_verified_cycle_s": median(verified) if verified else None,
        "cycles": cycles,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("paths", nargs="+", type=Path, help="Formatted batch or attempt directories")
    args = parser.parse_args()
    paths = [attempt for path in args.paths for attempt in (
        sorted((path / "attempts").iterdir()) if (path / "attempts").is_dir() else [path]
    )]
    attempts = [measure(path) for path in paths
                if (path / "control.jsonl").exists() and (path / "backend.jsonl").exists()]
    if not attempts:
        parser.error("No formatted attempt logs found")
    by_outcome = {}
    for outcome in sorted({attempt["outcome"] for attempt in attempts}):
        rows = [attempt for attempt in attempts if attempt["outcome"] == outcome]
        by_outcome[outcome] = {"attempt_count": len(rows)}
        for field in ("preview_compute_s", "execute_to_first_motion_s", "execute_wait_s"):
            values = [row[field] for row in rows if row[field] is not None]
            by_outcome[outcome][field] = median(values) if values else None
    cycles = [cycle for path in args.paths if (cycle := measure_cycles(path))]
    print(json.dumps({
        "attempts": attempts, "medians_by_outcome": by_outcome, "batches": cycles,
    }, indent=2))


if __name__ == "__main__":
    main()
