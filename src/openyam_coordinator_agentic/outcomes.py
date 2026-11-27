"""Typed workflow results, converted only when crossing an agent-tool boundary."""

from dataclasses import dataclass, field
from typing import Any


@dataclass
class WorkflowOutcome:
    success: bool
    message: str
    error_code: str | None = None
    metadata: dict[str, Any] = field(default_factory=dict)

    @classmethod
    def ok(cls, message: str, **metadata: Any) -> "WorkflowOutcome":
        return cls(True, message, metadata=metadata)

    @classmethod
    def fail(cls, error_code: str, message: str) -> "WorkflowOutcome":
        return cls(False, message, error_code)

    def to_skill_result(self):
        from dimos.agents.skill_result import SkillResult

        return SkillResult(
            message=self.message,
            metadata={**self.metadata, "success": self.success, "error_code": self.error_code},
        )
