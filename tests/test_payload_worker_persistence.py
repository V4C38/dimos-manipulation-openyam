"""A completed macro task cannot drop attachment geometry from later manual plans."""

import pickle
import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock

from pydantic import BaseModel

from dimos.ar.manipulation.adapter import DimOSManipulationAdapter
from dimos.ar.manipulation.payload import PayloadBox
from dimos.ar.manipulation.runtime import ManipulationRuntime
from dimos.ar.manipulation.task import TaskContext
from dimos.manipulation.manipulation_spec import PlanResult, PlanStatus
from dimos.manipulation.planning.spec.config import RobotModelConfig
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.robot.assets.model import RobotModel


class WorkerConfig(BaseModel):
    model: RobotModelConfig


def test_manual_checked_worker_retains_payload_after_task_retirement(monkeypatch):
    model = RobotModel.from_urdf_string("""<robot name="fixture">
      <link name="base"/><link name="palm"/><link name="tcp"/>
      <joint name="arm" type="revolute"><parent link="base"/><child link="palm"/>
        <axis xyz="0 0 1"/><limit lower="-1" upper="1" velocity="1" acceleration="1" effort="1"/>
      </joint><joint name="mount" type="fixed"><parent link="palm"/><child link="tcp"/></joint>
    </robot>""")
    module = SimpleNamespace(
        config=WorkerConfig(model=RobotModelConfig(model=model, joint_names=["arm"])),
        clear_planned_path=Mock(),
        _control_coordinator=Mock(),
        _world_monitor=SimpleNamespace(world=SimpleNamespace(get_obstacles=list)),
        _command_lock=threading.RLock(),
        _begin=Mock(return_value=1),
        _finish=Mock(return_value=True),
    )
    adapter = DimOSManipulationAdapter(module)
    runtime = ManipulationRuntime(adapter)
    worker = Mock(closed=False)
    worker.call.return_value = PlanResult(
        PlanStatus.SUCCEEDED, plan=SimpleNamespace(plan_id="manual")
    )
    factory = Mock(return_value=worker)
    monkeypatch.setattr("dimos.ar.manipulation.adapter.PlanningWorker", factory)
    poses = {"arm": PoseStamped()}
    assert adapter.plan_to_poses(poses, speed_scale=1.0).succeeded

    context = TaskContext("task", 1, "actor", "arm", "epoch", time.monotonic() + 10)
    runtime.reserve_task(context)
    payload = PayloadBox("object", 3, "tcp", (0.04, 0.04, 0.08), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    runtime.task_command(context, "set_payload", {"payload": payload})
    runtime.retire_task(context)
    assert runtime.tasks.current is None
    assert adapter.payload is payload
    assert adapter.plan_to_poses(poses, speed_scale=1.0).succeeded

    # The same startup config serves each call. The worker selects the exact
    # baked model from the payload supplied by the authoritative snapshot.
    factory.assert_called_once_with(module.config, advisory=False)
    worker.close.assert_not_called()
    before, after = worker.call.call_args_list
    assert before.args[0] == after.args[0] == "plan_to_poses"
    assert pickle.loads(before.kwargs["scene"]) == ([], None)
    assert pickle.loads(after.kwargs["scene"]) == ([], payload)
    assert "planning_model" not in after.kwargs
