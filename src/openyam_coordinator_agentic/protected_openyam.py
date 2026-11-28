"""OpenYAM diagnostics composed with the standard AR motor protection."""

from dimos.ar.manipulation.protected_hardware import (
    ProtectedOpenYamConfig,
    ProtectedOpenYamConnection,
)
from openyam_coordinator_agentic.openyam_adapter import (
    DiagnosticOpenYamConnection,
    DiagnosticOpenYamConnectionConfig,
)


class ProtectedDiagnosticOpenYamConfig(DiagnosticOpenYamConnectionConfig, ProtectedOpenYamConfig):
    """Native hardware definition and AR soft limits."""


class ProtectedDiagnosticOpenYamConnection(DiagnosticOpenYamConnection, ProtectedOpenYamConnection):
    """Record measurements and commands through the protected connection."""

    config: ProtectedDiagnosticOpenYamConfig
