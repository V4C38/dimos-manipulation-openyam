"""Hardware-free planning process; the control lease never shares its GIL or world lock."""

from __future__ import annotations

from dataclasses import dataclass, field
import importlib
import os
import pickle
import socket
import struct
import subprocess
import sys
import threading
from typing import Any
from uuid import uuid4


@dataclass(frozen=True)
class PlanningWorkerSpec:
    """Startup configuration only; never decoded from client traffic."""

    module_class: str = "dimos.manipulation.manipulation_module:ManipulationModule"
    configuration: dict[str, Any] = field(default_factory=dict)
    execution_payload_overlay: bool = False

    def resolve(self) -> type[Any]:
        from dimos.manipulation.manipulation_module import ManipulationModule

        module, name = self.module_class.split(":", 1)
        selected = getattr(importlib.import_module(module), name)
        if not isinstance(selected, type) or not issubclass(selected, ManipulationModule):
            raise TypeError("worker class must derive from native ManipulationModule")
        return selected


WORKER_ACTIONS = frozenset(
    {
        "evaluate",
        "plan_to_joints",
        "plan_to_poses",
        "plan_to_poses_fast",
        "plan_grasp_transit",
        "plan_absolute_cartesian",
        "evaluate_grasp_contact",
        "check_configuration",
    }
)


def receive(channel: socket.socket) -> Any:
    def read(size: int) -> bytes:
        data = bytearray()
        while len(data) < size:
            part = channel.recv(size - len(data))
            if not part:
                raise EOFError("Planning worker closed")
            data.extend(part)
        return bytes(data)

    (size,) = struct.unpack("!I", read(4))
    if size > 64 * 1024 * 1024:
        raise ValueError("Planning reply too large")
    return pickle.loads(read(size))


def send(channel: socket.socket, value: Any) -> None:
    data = pickle.dumps(value, protocol=5)
    channel.sendall(struct.pack("!I", len(data)) + data)


def synchronize_scene(monitor: Any, snapshot: bytes) -> None:
    decoded = pickle.loads(snapshot)
    obstacles = decoded[0] if isinstance(decoded, tuple) else decoded
    for obstacle in monitor.world.get_obstacles():
        if not monitor.remove_obstacle(obstacle.name):
            raise ValueError("Planning scene could not retire an obstacle")
    for obstacle in obstacles:
        if not monitor.add_obstacle(obstacle):
            raise ValueError("Planning scene could not install an obstacle")


class PlanningWorker:
    payload_overlay_failed = False

    def __init__(self, config: Any, *, advisory: bool = False) -> None:
        self.channel, child = socket.socketpair()
        self.channel.settimeout(60)
        self.lock = threading.Lock()
        self._closed = False
        # Each local worker solves small IK systems. Avoid creating a BLAS
        # pool per CPU for every worker while the control loop is running.
        environment = os.environ.copy()
        environment.setdefault("OPENBLAS_NUM_THREADS", "1")
        environment.setdefault("OMP_NUM_THREADS", "1")
        command = [sys.executable, "-m", __name__, str(child.fileno())]
        if advisory:
            command.append("--advisory")
        self.process = subprocess.Popen(
            command,
            pass_fds=(child.fileno(),),
            stdin=subprocess.DEVNULL,
            env=environment,
        )
        child.close()
        try:
            send(self.channel, config)
            reply = receive(self.channel)
        except BaseException:
            self.close()
            raise
        if reply is not True:
            self.close()
            raise RuntimeError(str(reply))

    @property
    def closed(self) -> bool:
        return self._closed

    def call(self, action: str, feedback: Any, *args: Any, **kwargs: Any) -> Any:
        if action not in WORKER_ACTIONS:
            raise ValueError("unsupported planning worker action")
        with self.lock:
            if self._closed:
                raise RuntimeError("Planning worker retired")
            try:
                send(self.channel, (action, feedback, args, kwargs))
                ok, result = receive(self.channel)
            except (OSError, EOFError, ValueError, pickle.UnpicklingError, struct.error):
                # An unresolved reply cannot be attributed to a later target.
                self.close()
                raise
            if ok == "payload_overlay_failed":
                self.payload_overlay_failed = True
                self.close()
                raise RuntimeError(result)
            if ok is None:
                self.close()
                raise RuntimeError(result)
        if not ok:
            raise ValueError(result)
        return result

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        # Wake a different thread blocked on a retired planning reply.
        try:
            self.channel.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        self.channel.close()
        self.process.terminate()
        try:
            self.process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()


def main(fd: int, *, advisory: bool = False) -> None:
    from dimos.ar.manipulation.model_config import validate_soft_endpoint, validate_soft_trajectory
    from dimos.ar.manipulation.payload import (
        PayloadBox,
        configure_payload_collision_pairs,
        install_preview_payload,
        remove_preview_payload,
        supports_preview_payload_overlay,
    )
    from dimos.manipulation.manipulation_module import (
        ManipulationModuleConfig,
    )
    from dimos.manipulation.planning.factory import create_planning_specs, create_world
    from dimos.manipulation.visualization.operator import ManipulationOperator, PoseTargetRequest

    def create_context(config: Any) -> tuple[Any, Any]:
        specification = getattr(config, "planning_worker_spec", None) or PlanningWorkerSpec()
        selected = specification.resolve()
        module = selected(
            **(
                {
                    key: value
                    for key, value in config.model_dump().items()
                    if key in ManipulationModuleConfig.model_fields
                    and key not in {"instance_name", "rpc_name"}
                }
                | specification.configuration
                | {"rpc_name": f"ARPlanningWorker/{uuid4().hex}"}
            ),
            instance_name="ARPlanningWorker",
        )
        world = create_world(backend=config.world_backend, visualization=config.visualization)
        specs = create_planning_specs(
            world=world,
            world_backend=config.world_backend,
            planner=config.planner,
            kinematics=config.kinematics,
            trajectory_parametrization=config.trajectory_parametrization,
        )
        module._world_monitor = specs.world_monitor
        module._planner = specs.planner
        module._kinematics = specs.kinematics
        module._trajectory_parametrizer = specs.trajectory_parametrizer
        module._world_monitor.load_model(config.model)
        module._world_monitor.finalize()
        configure_payload_collision_pairs(world, config.model)
        # This process provides planning only. The live module owns execution.
        module._started = True
        return module, world

    channel = socket.socket(fileno=fd)
    try:
        config = receive(channel)
        module, world = create_context(config)
        base_context = config, module, world
        base_model = config.model
        worker_spec = getattr(config, "planning_worker_spec", None)
        allow_overlay = (
            (advisory or (worker_spec is not None and worker_spec.execution_payload_overlay))
            and config.world_backend == "roboplan"
            and supports_preview_payload_overlay(base_model)
        )
        active_overlay = None
        alternate_context = None
        modeled_payload = None
        payload_model = None
        send(channel, True)
        previous_solutions: dict[str, Any] = {}
        previous_context: Any = None
        previous_scene: bytes | None = None
        while True:
            action, feedback, args, kwargs = receive(channel)
            try:
                if action not in WORKER_ACTIONS:
                    raise ValueError("unsupported planning worker action")
                if feedback is None:
                    raise ValueError("No joint feedback")
                model = kwargs.pop("planning_model", None)
                scene = kwargs.pop("scene", None)
                if scene is None:
                    raise ValueError("Planning requires an authoritative scene snapshot")
                if model is not None and not advisory:
                    raise ValueError("Execution planning selects the model from its scene")
                payload = None
                if model is None or allow_overlay:
                    decoded = pickle.loads(scene)
                    payload = decoded[1] if isinstance(decoded, tuple) else None
                    if payload is not None and not isinstance(payload, PayloadBox):
                        raise ValueError("Planning scene contains an invalid payload")
                    if payload is not None and payload != modeled_payload:
                        payload_model = payload.model_config(base_model)
                        modeled_payload = payload
                if model is None and payload is not None:
                    model = payload_model
                # Both paths use the payload from the authoritative scene.
                # Explicit advisory model overrides still use a baked context.
                overlay = payload if allow_overlay and model == payload_model else None
                selected_context = base_context
                if overlay is None and model is not None and model != base_model:
                    if alternate_context is None or model != alternate_context[0].model:
                        replacement = base_context[0].model_copy(update={"model": model})
                        next_module, next_world = create_context(replacement)
                        if alternate_context is not None:
                            alternate_context[1]._world_monitor.stop_all_monitors()
                        alternate_context = replacement, next_module, next_world
                    selected_context = alternate_context
                if selected_context[1] is not module:
                    config, module, world = selected_context
                    previous_scene = previous_context = None
                    previous_solutions.clear()
                if scene != previous_scene or overlay != active_overlay:
                    previous_scene = None
                    previous_solutions.clear()
                    try:
                        if active_overlay is not None:
                            remove_preview_payload(base_context[2])
                        synchronize_scene(module._world_monitor, scene)
                        if overlay is not None:
                            install_preview_payload(world, overlay, model)
                    except Exception as exc:
                        if overlay is None and active_overlay is None:
                            raise
                        # A partial native edit cannot be rolled back with
                        # certainty. Retire this worker before the next request.
                        send(channel, (
                            None if advisory else "payload_overlay_failed",
                            f"Payload planning world retired: {exc}",
                        ))
                        return
                    active_overlay = overlay
                    previous_scene = scene
                world.sync_from_joint_state(feedback)
                checked_model = model if model is not None else config.model
                if action == "check_configuration":
                    result = world.check_config_collision_free(feedback)
                elif action == "evaluate":
                    group, pose = args
                    context = kwargs.pop("seed_context", None)
                    if context != previous_context:
                        previous_solutions.clear()
                        previous_context = context
                    result = ManipulationOperator(
                        module, module._world_monitor
                    ).evaluate_pose_target(
                        PoseTargetRequest({group: pose}, seed=previous_solutions.get(group))
                    )
                    if result.success and result.target_joints is not None:
                        endpoint_policy = getattr(module, "_endpoint_failure", None)
                        if endpoint_policy is not None:
                            failure = endpoint_policy(result.target_joints, pose, group)
                            if failure:
                                raise ValueError(failure)
                        validate_soft_endpoint(
                            checked_model,
                            dict(
                                zip(
                                    result.target_joints.name,
                                    result.target_joints.position,
                                    strict=True,
                                )
                            ),
                        )
                        previous_solutions[group] = result.target_joints
                else:
                    result = getattr(module, action)(*args, **kwargs)
                    if (
                        action != "evaluate_grasp_contact"
                        and result.succeeded
                        and result.plan is not None
                    ):
                        trajectory = result.plan.trajectory
                        validate_soft_trajectory(
                            checked_model,
                            trajectory,
                            dict(zip(feedback.name, feedback.position, strict=True)),
                        )
                        validate_soft_endpoint(
                            checked_model,
                            dict(
                                zip(
                                    trajectory.joint_names,
                                    trajectory.points[-1].positions,
                                    strict=True,
                                )
                            ),
                        )
                send(channel, (True, result))
            except Exception as exc:  # noqa: BLE001 — serialize native planner errors across the process boundary
                send(channel, (False, str(exc)))
    except EOFError:
        pass
    except Exception as exc:  # noqa: BLE001 — child initialization failures use the same error channel
        send(channel, str(exc))
    finally:
        channel.close()


if __name__ == "__main__":
    main(int(sys.argv[1]), advisory="--advisory" in sys.argv[2:])
