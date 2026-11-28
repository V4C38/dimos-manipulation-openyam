"""Passive bounded diagnostics around the native OpenYAM connection.

The native connection owns holding and protection. This module neither adds a
control task nor creates a second hardware adapter.
"""

from collections import deque
from dataclasses import replace
import threading
import time

from dimos.core.core import rpc
from dimos.robot.manipulators.damiao.robot import DamiaoRobot
from dimos.robot.manipulators.openyam.config import OPENYAM
from dimos.robot.manipulators.openyam.connection import OpenYamConnection, OpenYamConnectionConfig
from dimos.robot.manipulators.openyam.coordinator import OpenYamCoordinator
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


class DiagnosticOpenYamConnectionConfig(OpenYamConnectionConfig):
    """Carry the reviewed robot definition across worker serialization."""

    robot_definition: DamiaoRobot | None = None


class DiagnosticOpenYamConnection(OpenYamConnection):
    """Observe accepted native writes without changing their semantics."""

    config: DiagnosticOpenYamConnectionConfig

    @classmethod
    def blueprint(cls, **kwargs):
        from dimos.core.coordination.blueprints import Blueprint

        kwargs.setdefault("robot_definition", cls.robot)
        return Blueprint.create(cls, **kwargs)

    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        if self.config.robot_definition is not None:
            self.robot = self.config.robot_definition
        self._trace = deque(maxlen=200)
        self._trace_lock = threading.Lock()

    def write(self, values):
        super().write(values)
        with self._trace_lock:
            self._trace.append({"ts": time.time(), "command": dict(values)})

    def _read_state(self):
        reading = super()._read_state()
        with self._trace_lock:
            self._trace.append(
                {
                    "ts": time.time(),
                    "feedback_q": list(reading.position),
                    "feedback_dq": list(reading.velocity),
                    "feedback_tau": list(reading.effort),
                }
            )
        return reading

    @rpc
    def emit_motor_trace(self, reason: str) -> bool:
        with self._trace_lock:
            samples = list(self._trace)
        logger.warning("OpenYAM native connection trace", reason=reason, samples=samples)
        return True


def configured_connection(config, *, protected: bool = False):
    """Select measured gains while preserving native hardware and gravity models."""
    from openyam_coordinator_agentic.model_roles import select_model_roles

    roles = select_model_roles(config.collision_model, OPENYAM)
    robot = replace(OPENYAM, model=roles.hardware_model, gravity_model=roles.gravity_model)
    if config.arm_control is not None:
        bus = replace(
            robot.buses[0],
            kp=list(config.arm_control.kp[:6]),
            kd=list(config.arm_control.kd[:6]),
        )
        robot = replace(robot, buses=[bus])
    # The stable module class selects declarations during composition. Its
    # blueprint captures this definition explicitly so spawned workers receive
    # the same measured gains and models rather than a fresh import's defaults.
    connection = DiagnosticOpenYamConnection
    if protected:
        from openyam_coordinator_agentic.protected_openyam import (
            ProtectedDiagnosticOpenYamConnection,
        )

        connection = ProtectedDiagnosticOpenYamConnection
    connection.robot = robot
    return connection


class OpenYamDiagnosticCoordinator(OpenYamCoordinator):
    """Native single coordinator, with passive diagnostic compatibility RPC."""

    @rpc
    def emit_motor_trace(self, reason: str) -> bool:
        logger.warning("OpenYAM tracking diagnostic", reason=reason)
        return True
