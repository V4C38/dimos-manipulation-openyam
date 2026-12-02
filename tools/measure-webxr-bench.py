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


def measure_handoffs(events, start, intervals):
    """Measure handoffs within the task's Execute-to-terminal interval."""
    motion_ended = close_started = release_started = None
    endpoint_waits = []
    closes = []
    releases = []
    release_at = None
    for stamp, event in events:
        name = event.get("event", "")
        if TRAJECTORY.match(name):
            motion_ended = None
        elif name == "Trajectory completed":
            motion_ended = stamp
        elif name == "Arm operation finished" and event.get("phase") == "motion":
            if motion_ended is not None and event.get("status") == "completed":
                endpoint_waits.append(stamp - motion_ended)
            motion_ended = None
        elif name == "OpenYAM close requested":
            close_started = stamp
        elif name == "OpenYAM close completed" and close_started is not None:
            closes.append(stamp - close_started)
            close_started = None
        elif name == "OpenYAM measured release pose":
            release_started = stamp
        elif name == "OpenYAM full-scene clearance after release" and release_started is not None:
            releases.append(stamp - release_started)
            release_at = stamp
            release_started = None
    motion_to_release = [
        (dispatch, min(finish, release_at))
        for dispatch, finish in intervals
        if release_at is not None and dispatch < release_at
    ]
    return {
        "endpoint_wait_s": sum(endpoint_waits) if endpoint_waits else None,
        "endpoint_wait_legs": len(endpoint_waits),
        "close_s": sum(closes) if closes else None,
        "release_handoff_s": sum(releases) if releases else None,
        "commanded_motion_to_release_s": union_duration(motion_to_release) if motion_to_release else None,
        "execute_to_release_check_s": release_at - start if release_at is not None else None,
    }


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
    events = []
    if start is not None and end is not None:
        for event in backend:
            if "timestamp" not in event:
                continue
            stamp = datetime.fromisoformat(event["timestamp"]).timestamp()
            if start <= stamp < end:
                events.append((stamp, event))
                match = TRAJECTORY.match(event.get("event", ""))
                if match:
                    intervals.append((stamp, min(end, stamp + float(match[1]))))
    commanded = union_duration(intervals) if intervals else None
    stamps = {
        event["event"]: stamp for stamp, event in events
        if task_id is not None and event.get("task_id") == task_id and "event" in event
    }
    release = stamps.get("OpenYAM placement release verified")
    ready = stamps.get("OpenYAM Ready settled")
    return {
        "attempt": attempt.name,
        "outcome": terminal["outcome"] if terminal else "incomplete",
        "preview_compute_s": (payload["at"] - preview["at"]) / 1000 if payload else None,
        "execute_to_first_motion_s": min(a for a, _ in intervals) - start if intervals else None,
        "execute_to_terminal_s": end - start if end is not None else None,
        "execute_to_verified_release_s": release - start if release is not None else None,
        "release_to_ready_s": ready - release if ready is not None and release is not None else None,
        "commanded_motion_s": commanded,
        "execute_wait_s": end - start - commanded if commanded is not None else None,
        **measure_handoffs(events, start, intervals),
    }


def measure_cycles(batch):
    checkpoint = batch / "summary.json"
    if not checkpoint.is_file():
        return None
    summary = json.loads(checkpoint.read_text())
    results = summary.get("results", [])
    by_id = {}
    events = batch / "batch.jsonl"
    if events.is_file():
        for event in read(events):
            if attempt_id := event.get("attempt_id"):
                by_id.setdefault(attempt_id, []).append(event)
    cycles = []
    for result in results:
        if result["outcome"] == "not_started":
            continue
        duration = result.get("cycle_s")
        if duration is None:
            # Archived physical runs predate the explicit cycle receipt.
            records = by_id.get(result["id"], [])
            start = next((record["at"] for record in records if record["type"] == "bench-test"), None)
            end = next((
                record["at"] for record in reversed(records) if record["type"] == "thermal-check"
            ), None)
            if start is not None and end is not None and result["outcome"] in {"completed", "failed", "rejected"}:
                duration = (end - start) / 1000
        cycles.append({
            "id": result["id"],
            "cycle_s": duration,
            "verified": bool(
                result["outcome"] == "completed" and result.get("arm_moved")
                and (result.get("home_verified") or result.get("ready_verified"))
                and (result.get("placement") or {}).get("verified") and not result.get("uncertain")
            ),
        })
    durations = [cycle["cycle_s"] for cycle in cycles if cycle["cycle_s"] is not None]
    verified = [cycle for cycle in cycles if cycle["verified"]]
    successful_times = [cycle["cycle_s"] for cycle in verified if cycle["cycle_s"] is not None]
    supervisor = batch.parent / "supervisor.jsonl"
    suite_s = None
    if supervisor.is_file():
        records = list(read(supervisor))
        if (records and records[0]["type"] == "supervisor-started"
                and records[-1]["type"] == "supervisor-finished" and records[-1].get("shutdown")):
            suite_s = (records[-1]["at"] - records[0]["at"]) / 1000
    return {
        "batch": str(batch),
        "suite_s": suite_s,
        "planned_attempts": summary.get("planned_attempts"),
        "batch_error": summary.get("reason"),
        "count": len(cycles),
        "verified_count": len(verified),
        "median_cycle_s": median(durations) if durations else None,
        "median_verified_cycle_s": median(successful_times) if successful_times and len(successful_times) == len(verified) else None,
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

    by_outcome = {}
    for outcome in sorted({attempt["outcome"] for attempt in attempts}):
        rows = [attempt for attempt in attempts if attempt["outcome"] == outcome]
        by_outcome[outcome] = {"attempt_count": len(rows)}
        for field in (
            "preview_compute_s", "execute_to_first_motion_s", "execute_to_terminal_s",
            "execute_to_verified_release_s", "release_to_ready_s",
            "commanded_motion_s", "execute_wait_s", "endpoint_wait_s", "close_s",
            "release_handoff_s", "execute_to_release_check_s", "commanded_motion_to_release_s",
        ):
            values = [row[field] for row in rows if row[field] is not None]
            by_outcome[outcome][field] = median(values) if values else None
    cycles = [cycle for path in args.paths if (cycle := measure_cycles(path))]
    if not attempts and not cycles:
        parser.error("No batch or formatted attempt logs found")
    print(json.dumps({
        "attempts": attempts, "medians_by_outcome": by_outcome, "batches": cycles,
    }, indent=2))


if __name__ == "__main__":
    main()
