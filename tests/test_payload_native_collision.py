"""The native world distinguishes allowed finger contact from palm/environment."""

from dimos.ar.manipulation.payload import PayloadBox, configure_payload_collision_pairs
from dimos.manipulation.planning.groups.models import PlanningGroupDefinition
from dimos.manipulation.planning.spec.config import RobotModelConfig
from dimos.manipulation.planning.spec.enums import ObstacleType
from dimos.manipulation.planning.spec.models import Obstacle
from dimos.manipulation.planning.spec.validation import prepare_robot_model
from dimos.manipulation.planning.world.roboplan_world import RoboPlanWorld
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.assets.model import RobotModel


def config():
    source = """<robot name="contact_fixture">
    <link name="base"/><link name="palm">
      <collision name="palm"><geometry><box size="0.1 0.1 0.1"/></geometry></collision>
      <collision name="tip_left_sweep_0"><origin xyz="0.3 0 0"/>
        <geometry><box size="0.1 0.1 0.1"/></geometry></collision>
    </link><link name="tcp"/>
    <joint name="arm" type="revolute"><parent link="base"/><child link="palm"/>
      <axis xyz="0 0 1"/><limit lower="-3" upper="3" effort="1" velocity="1" acceleration="1"/>
    </joint>
    <joint name="tcp_mount" type="fixed"><parent link="palm"/><child link="tcp"/></joint>
    </robot>"""
    return RobotModelConfig(
        model=RobotModel.from_urdf_string(source),
        joint_names=["arm"],
        base_link="base",
        planning_groups=[PlanningGroupDefinition("arm", ("arm",), "base", "tcp")],
    )


def world(payload_x, finger_contact=True):
    value = config()
    if not finger_contact:
        # Explicit non-contact baseline: keep the swept geometry on the palm.
        value = value.model_copy(
            update={
                "model": RobotModel.from_urdf_string(
                    value.model.load().xml.replace("tip_left_sweep_0", "unapproved_finger")
                )
            }
        )
    attached = PayloadBox(
        "object", 1, "tcp", (0.16, 0.04, 0.04), (payload_x, 0.0, 0.0), (0.0, 0.0, 0.0)
    ).model_config(value)
    native = RoboPlanWorld()
    native.load_model(prepare_robot_model(attached))
    native.finalize()
    configure_payload_collision_pairs(native, attached)
    return native


def test_native_swept_contact_allowed_but_same_overlap_without_exclusion_rejected():
    state = JointState(name=["arm"], position=[0.0])
    assert world(0.3).check_config_collision_free(state)
    assert not world(0.3, finger_contact=False).check_config_collision_free(state)


def test_native_payload_palm_overlap_is_rejected():
    assert not world(0.0).check_config_collision_free(JointState(name=["arm"], position=[0.0]))


def test_native_payload_environment_overlap_and_rotated_clearance():
    native = world(0.3)
    assert native.add_obstacle(
        Obstacle(
            name="wall",
            obstacle_type=ObstacleType.BOX,
            pose=PoseStamped(position=[0.37, 0.0, 0.0]),
            dimensions=[0.01, 0.01, 0.01],
        )
    )
    assert not native.check_config_collision_free(JointState(name=["arm"], position=[0.0]))
    assert native.check_config_collision_free(JointState(name=["arm"], position=[1.57]))
    unloaded = RoboPlanWorld()
    unloaded.load_model(prepare_robot_model(config()))
    unloaded.finalize()
    assert unloaded.add_obstacle(
        Obstacle(
            name="wall",
            obstacle_type=ObstacleType.BOX,
            pose=PoseStamped(position=[0.37, 0.0, 0.0]),
            dimensions=[0.01, 0.01, 0.01],
        )
    )
    assert unloaded.check_config_collision_free(JointState(name=["arm"], position=[0.0]))
