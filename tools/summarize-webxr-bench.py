"""Build a compact, offline WebXR bench report from saved control and backend logs."""

from argparse import ArgumentParser
from bisect import bisect_left
from datetime import datetime
import json
from pathlib import Path
from statistics import median
from typing import Any

Record = dict[str, Any]

STAGE_EVENTS = {
    "Trajectory completed", "OpenYAM grasp tracking", "OpenYAM attained contact",
    "OpenYAM measured apple bite", "OpenYAM measured round-shell bite",
    "OpenYAM close requested", "OpenYAM close completed",
    "OpenYAM release requested", "OpenYAM release completed", "OpenYAM placement release verified",
    "OpenYAM Ready settled", "Arm operation finished",
}

VERIFICATION_FIELDS = ("object_release_verified", "placement_verified", "arm_recovery_verified")


def read_events(path: Path) -> list[Record]:
    with path.open() as log:
        return [json.loads(line) for line in log if line.strip()]


def backend_seconds(event: Record) -> float:
    return datetime.fromisoformat(event["timestamp"]).timestamp()


def attempt_report(path: Path, events: list[Record], checkpoint: Record) -> Record:
    control = read_events(path / "control.jsonl")
    start = control[0]["at"] / 1000
    home_file = path / "home-after.json"
    home = json.loads(home_file.read_text()) if home_file.exists() else None
    end = max(control[-1]["at"] / 1000, home["ts"] + .6 if home else start)
    ready = next((event for event in control if event["type"] == "ready"), {})
    preview = next((event for event in control if event["type"] == "preview_complete"), {})
    observed = next((event for event in control if event["type"] == "observed"), {})
    staged = next((event for event in control if event["type"] == "staged"), {})
    execute = next((event for event in control
                    if event["type"] == "spatial_intent_request" and event.get("action") == "execute"), {})
    request_id = checkpoint.get("request_id", execute.get("request_id"))
    receipt = next((event for event in control if event["type"] == "spatial_intent_result"
                    and event.get("request_id") == request_id and event.get("task_id")), {})
    task_id = checkpoint.get("task_id", receipt.get("task_id"))
    task = next((event for event in reversed(control) if event["type"] == "spatial_task"
                 and task_id and event.get("task_id") == task_id and event.get("outcome")), {})
    attempt_receipt = next(
        (event for event in reversed(control)
         if event["type"] == "attempt_result" and event.get("task_id") == task_id),
        {},
    )
    verification_receipt = attempt_receipt.get("controller_verification", {})
    controller_verification = {}
    for field in VERIFICATION_FIELDS:
        for record in (checkpoint, task, verification_receipt):
            if isinstance(record.get(field), bool):
                controller_verification[field] = record[field]
                break
    verification = next(
        (event for event in reversed(control) if event["type"] == "placement-verification"), {}
    )
    outcome = checkpoint.get("outcome")
    if outcome in (None, "started", "dispatched"):
        outcome = task.get("outcome") or ("previewed" if preview and not execute else "interrupted")
    rows = [event for event in events if start <= backend_seconds(event) <= end]
    if task_id:
        dispatches = [event for event in rows if event.get("task_id") == task_id
                      and event.get("event") == "OpenYAM retained dispatch timing"]
    else:
        dispatches = []
    stages = [
        (event["at"] / 1000, event["type"], event) for event in control
        if event["type"] in {
            "spatial_scan_result", "motion_preview", "spatial_intent_request", "ready",
            "placement-verification", "arm-motion-verified",
        } or event is task
    ]
    for event in rows:
        name = event.get("event", "")
        if name in STAGE_EVENTS or name.startswith("Executing trajectory"):
            stages.append((backend_seconds(event), name, event))
    if home:
        stages.append((home["ts"], "Verified home", home))
    return {
        "id": path.name,
        "path": str(path),
        "request_id": request_id,
        "task_id": task_id,
        "outcome": outcome,
        "try_number": checkpoint.get("try_number"),
        "arm_moved": checkpoint.get("arm_moved", True if any(
            event["type"] == "arm-motion-verified" for event in control
        ) else None),
        "reason": checkpoint.get("reason") or task.get("reason") or next((
            event.get("reason") for event in reversed(control) if event["type"] == "batch_stopped"
        ), None),
        "uncertain": checkpoint.get("uncertain", task.get("uncertain", bool(execute and not task))),
        "source_m": ready.get("source_m", observed.get("source_m")),
        "destination_m": ready.get("destination_m", staged.get("destination_m")),
        "closest_feasible_m": checkpoint.get("closest_feasible_m", attempt_receipt.get("closest_feasible_m")),
        "preview_to_execute_s": (execute["at"] - preview["at"]) / 1000 if execute and preview else None,
        "execute_to_terminal_s": (task["at"] - execute["at"]) / 1000 if execute and task else None,
        "home_error_rad": home.get("error_rad") if home else None,
        "controller_verification": controller_verification,
        "placement": checkpoint.get("placement", {
            field: value for field, value in verification.items()
            if field in {
                "verified", "object_id", "resting_m", "horizontal_error_m", "vertical_error_m",
                "observation_revision", "reason",
            }
        } or None),
        "dispatches": [
            {key: event.get(key) for key in ("plan_id", "presentation_s", "admission_s", "status")}
            for event in dispatches
        ],
        "_backend": rows,
        "_stages": sorted(stages, key=lambda stage: stage[0]),
    }


def frame_index(directories: list[Path]) -> tuple[list[float], list[Path]]:
    entries = []
    for directory in directories:
        for path in directory.glob("*.npz"):
            try:
                entries.append((float(path.stem), path.resolve()))
            except ValueError:
                continue
    entries.sort()
    return [item[0] for item in entries], [item[1] for item in entries]


def write_stages(
    path: Path, stages: list, times: list[float], frames: list[Path], export: bool,
) -> int:
    directory = path / "stages"
    directory.mkdir(exist_ok=True)
    index = []
    matches = 0
    for number, (stamp, label, record) in enumerate(stages, 1):
        name = f"{number:02d}-" + "".join(
            char if char.isalnum() else "-" for char in label[:45]
        ).strip("-")
        entry = {"name": name, "event_ts": stamp, "record": record}
        if times:
            point = bisect_left(times, stamp)
            options = range(max(0, point - 1), min(len(times), point + 1))
            closest = min(options, key=lambda i: abs(times[i] - stamp))
            gap = abs(times[closest] - stamp)
            entry["nearest_frame_s"] = round(gap, 4)
            if gap <= .6:
                entry["capture_file"] = str(frames[closest])
                matches += 1
                if export:
                    import cv2
                    import numpy as np

                    with np.load(frames[closest]) as pair:
                        (directory / (name + ".jpg")).write_bytes(pair["jpeg"].tobytes())
                        if not cv2.imwrite(
                            str(directory / (name + "-depth.png")), pair["depth"].astype("uint16"),
                        ):
                            raise OSError(f"Could not write depth image for {name}")
        index.append(entry)
    (directory / "index.json").write_text(json.dumps(index, indent=2) + "\n")
    return matches


def main() -> None:
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--batch", type=Path, required=True)
    parser.add_argument("--backend", type=Path, required=True)
    parser.add_argument("--rgbd", type=Path, action="append", default=[])
    parser.add_argument("--export-frames", action="store_true")
    args = parser.parse_args()
    if args.export_frames and not args.rgbd:
        parser.error("--export-frames requires --rgbd")

    backend = read_events(args.backend)
    times, frames = frame_index(args.rgbd)
    checkpoint = args.batch / "summary.json"
    batch = json.loads(checkpoint.read_text()) if checkpoint.exists() else {}
    results = {row["id"]: row for row in batch.get("results", [])}
    tries = {
        attempt["evidence_id"]: attempt
        for slot in results.values()
        for attempt in slot.get("tries", [])
    }
    reports = []
    attempts = args.batch / "attempts"
    for attempt in sorted(attempts.iterdir()) if attempts.exists() else ():
        if not (attempt / "control.jsonl").exists():
            continue
        report = attempt_report(attempt, backend, tries.get(attempt.name, results.get(attempt.name, {})))
        rows = report.pop("_backend")
        stages = report.pop("_stages")
        (attempt / "backend.jsonl").write_text("".join(json.dumps(event) + "\n" for event in rows))
        report.update(stage_count=len(stages),
                      rgbd_matches=write_stages(attempt, stages, times, frames, args.export_frames))
        reports.append(report)

    dispatches = [entry for attempt in reports for entry in attempt["dispatches"]]
    timings = {}
    for key in ("presentation_s", "admission_s"):
        values = [entry[key] for entry in dispatches if isinstance(entry[key], (int, float))]
        if values:
            timings[key] = {"count": len(values), "median": median(values),
                            "min": min(values), "max": max(values)}
    summary = {
        "batch": str(args.batch.resolve()), "backend": str(args.backend.resolve()),
        "attempts": reports, "retained_dispatch_timing": timings,
        "not_started": [row["id"] for row in results.values() if row["outcome"] == "not_started"],
        "planned_attempts": batch.get("planned_attempts"),
        "verified_physical_attempts": batch.get("verified_physical_attempts"),
        "physical_runs": batch.get("physical_runs"),
        "motion_tries": batch.get("motion_tries"),
        "reason": batch.get("reason"),
        "controller_verification_counts": {
            field: sum(row["controller_verification"].get(field) is True for row in reports)
            for field in VERIFICATION_FIELDS
        },
        "verified_placements": sum((row.get("placement") or {}).get("verified") is True
                                    for row in reports),
    }
    (args.batch / "evidence-summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps({
        "attempts": [{key: row[key] for key in (
            "id", "try_number", "arm_moved", "task_id", "outcome", "reason", "execute_to_terminal_s",
            "home_error_rad", "rgbd_matches", "placement", "controller_verification",
        )} for row in reports],
        "not_started": summary["not_started"], "reason": summary["reason"],
        "planned_attempts": summary["planned_attempts"],
        "verified_physical_attempts": summary["verified_physical_attempts"],
        "physical_runs": summary["physical_runs"], "motion_tries": summary["motion_tries"],
        "verified_placements": summary["verified_placements"],
        "controller_verification_counts": summary["controller_verification_counts"],
        "retained_dispatch_timing": timings,
    }, indent=2))


if __name__ == "__main__":
    main()
