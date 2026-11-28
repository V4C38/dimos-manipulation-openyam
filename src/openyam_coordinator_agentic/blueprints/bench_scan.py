"""Live workbench scanning with the fixed camera and the arm powered off."""

from dimos.ar.manipulation.model import ReferencePose
from dimos.ar.module import ARModule, LocalizationConfig, LocalizationProviderConfig
from dimos.ar.robot.profiles.profile import FiducialMarkerMount, RobotName
from dimos.core.coordination.blueprints import autoconnect
from dimos.hardware.sensors.camera.realsense.camera import RealSenseCamera
from openyam_coordinator_agentic.config import load_workspace_config
from openyam_coordinator_agentic.dense_scene_registration import DenseObjectSceneRegistrationModule
from openyam_coordinator_agentic.spatial_scan import SpatialScanModule
from openyam_coordinator_agentic.workspace_module import WorkspaceMountModule

config = load_workspace_config()
perception = config.perception

openyam_ar_bench_scan = autoconnect(
    RealSenseCamera.blueprint(
        serial_number=config.camera_serial,
        width=perception.color_width,
        height=perception.color_height,
        fps=perception.fps,
        align_depth_to_color=True,
        enable_pointcloud=False,
        enable_imu=False,
    ),
    DenseObjectSceneRegistrationModule.blueprint(
        target_frame="world",
        distance_threshold=0.05,
        support_plane_z_m=config.bench_top_z_m,
        bench_center_m=config.bench_center_m,
        bench_size_m=config.bench_size_m,
        bench_quaternion_xyzw=config.bench_quaternion_xyzw,
        **perception.model_dump(exclude={"color_width", "color_height", "fps"}),
    ),
    WorkspaceMountModule.blueprint(mount=config.camera_mount()),
    SpatialScanModule.blueprint(),
    ARModule.blueprint(
        robot=RobotName.OPENYAM,
        ip_relay_url=None,
        stationary_base=ReferencePose(),
        workbench_camera=ReferencePose(
            position=config.camera_translation_m, orientation=config.camera_quaternion_xyzw
        ),
        localization=LocalizationConfig(
            providers=[LocalizationProviderConfig(type="fiducial_marker")]
        ),
        fiducial_marker_mounts=[
            FiducialMarkerMount(
                marker_id=config.calibration_tag_id,
                size_m=config.calibration_tag_size_m,
                position=tuple(config.calibration_tag_center_from_arm_axis_m),
                orientation=tuple(config.calibration_tag_quaternion_xyzw),
            )
        ],
    ),
).global_config(n_workers=5)
