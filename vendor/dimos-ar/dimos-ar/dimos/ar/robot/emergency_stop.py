from __future__ import annotations

from collections.abc import Callable, Sequence
from typing import Any
from uuid import uuid4

from dimos.utils.logging_config import setup_logger

logger = setup_logger()


class EmergencyStopController:
    def __init__(
        self,
        *,
        estop_available: bool,
        effects: Sequence[Callable[[], bool]],
        manipulation: bool = False,
    ) -> None:
        self._estop_available = estop_available
        self._effects = tuple(effects)
        self._manipulation = manipulation
        self._requested = False
        self._native_stopped = False
        self._native_resumable = False
        self._native_resume_reason = "Waiting for arm stop confirmation"
        self._resume_failed = False
        self._stop_id: str | None = None
        self._resuming = False

    @property
    def stopped(self) -> bool:
        return self._requested or self._native_stopped

    def snapshot(self) -> dict[str, Any]:
        return {
            "stopped": self.stopped,
            "can_resume": self.stopped
            and not self._resuming
            and (not self._manipulation or self._native_resumable),
            **({"stop_id": self._stop_id} if self.stopped else {}),
            **({"resume_reason": reason} if (reason := self.resume_reason) else {}),
        }

    @property
    def resume_reason(self) -> str | None:
        if not self.stopped:
            return None
        if self._resuming:
            return "Resuming operation"
        if self._manipulation and not self._native_resumable:
            return self._native_resume_reason
        if self._resume_failed:
            return "Resume failed. Try again."
        return None

    def observe_manipulation(self, snapshot: dict[str, Any]) -> None:
        self._manipulation = True
        if snapshot.get("stopped") is True and not self.stopped:
            self._stop_id = uuid4().hex
            self._resume_failed = False
        if "stopped" in snapshot:
            self._native_stopped = snapshot["stopped"] is True
        protection = snapshot.get("protection") or {}
        reason = ""
        if protection.get("state") == "fault" or snapshot.get("execution") == "fault":
            reason = "Check arm fault"
        elif snapshot.get("available") is not True:
            reason = "Waiting for arm feedback"
        elif not self._native_stopped or snapshot.get("stop_confirmed") is not True:
            reason = "Waiting for arm stop confirmation"
        elif (snapshot.get("following") is True or snapshot.get("operation") is not None
              or snapshot.get("execution") in {"accepted", "executing", "uncertain"}):
            reason = "Waiting for arm motion to stop"
        elif protection.get("state") == "paused" and protection.get("resumable") is not True:
            reason = "Motor cooling" if protection.get("reason") == "Motor temperature" else "Waiting for arm protection"
        self._native_resumable = not reason
        self._native_resume_reason = reason

    def begin_resume(self, stop_id: str) -> bool:
        if stop_id != self._stop_id or self.snapshot()["can_resume"] is not True:
            return False
        self._resuming = True
        self._resume_failed = False
        logger.info("operation resume started", stop_id=stop_id)
        return True

    def finish_resume(self, stop_id: str, *, succeeded: bool) -> bool:
        if stop_id != self._stop_id or not self._resuming:
            return False
        self._resuming = False
        self._resume_failed = not succeeded
        if succeeded:
            self._requested = self._native_stopped = self._native_resumable = False
            self._stop_id = None
        logger.info("operation resume completed", stop_id=stop_id, succeeded=succeeded)
        return succeeded

    def on_estop_request(self) -> bool:
        if self._estop_available:
            self._requested = True
            self._native_resumable = False
            self._native_resume_reason = "Waiting for arm stop confirmation"
            self._resume_failed = False
            self._stop_id = uuid4().hex
            self._resuming = False
        return self._run(reason="request")

    def on_last_disconnect(self) -> bool:
        return self._run(reason="last_disconnect")

    def controlled_stop(self) -> bool:
        return self._run(reason="controlled_stop")

    def _run(self, *, reason: str) -> bool:
        if not self._estop_available:
            return False
        logger.info("estop" if reason == "request" else "controlled stop", reason=reason)
        changed = False
        for effect in self._effects:
            if effect():
                changed = True
        return changed
