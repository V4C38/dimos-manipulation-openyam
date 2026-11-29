from dimos.ar.replication.interaction import InteractionCoordinator, InteractionRequest


def stage(owner, actor="a", object_id="cup", sequence=0):
    grant = owner.handle(
        actor,
        InteractionRequest(
            f"grab-{owner.revision}",
            "acquire",
            owner.epoch,
            kind="object_placement",
            object_id=object_id,
            acquisition_id=f"grab-{owner.revision}",
            position=(1.0, 2.0, 3.0),
            orientation=(0.0, 0.0, 0.6, 0.8),
        ),
    )
    assert grant.status == "accepted"
    release = owner.handle(
        actor,
        InteractionRequest(
            f"release-{owner.revision}",
            "release",
            owner.epoch,
            lease_id=grant.lease_id,
            sequence=sequence,
        ),
    )
    assert release.status == "accepted"
    return owner.target_for("object", object_id)


def owner():
    coordinator = InteractionCoordinator(clock=lambda: 100.0)
    coordinator.connect("a")
    coordinator.connect("b")
    return coordinator


def test_release_stages_full_pose_in_agent_mode_without_native_commit():
    coordinator = owner()
    coordinator.confirm_native_mode("agent")
    target = stage(coordinator)
    assert target.phase == "staged"
    assert target.position == (1.0, 2.0, 3.0)
    assert target.orientation == (0.0, 0.0, 0.6, 0.8)
    assert target.object_id == "cup" and target.group_id is None
    assert coordinator.authority is None
    assert not coordinator.motion_busy
    assert coordinator.staged_object("cup", target.revision, "a", coordinator.epoch) == target
    assert coordinator.staged_object("cup", target.revision, "b", coordinator.epoch) is None


def test_admission_consumes_once_across_request_cache_eviction():
    coordinator = owner()
    target = stage(coordinator)
    calls = []

    def submit(staged):
        assert coordinator.agent_busy
        calls.append(staged)
        return {"status": "accepted", "task_id": "task-1"}

    result = coordinator.admit_object_target("cup", target.revision, "a", coordinator.epoch, submit)
    for i in range(200):
        coordinator.handle("a", InteractionRequest(f"snapshot-{i}", "snapshot"))
    assert (
        coordinator.admit_object_target("cup", target.revision, "a", coordinator.epoch, submit)
        == result
    )
    assert len(calls) == 1
    assert (
        coordinator.admit_object_target("cup", target.revision, "b", coordinator.epoch, submit)[
            "status"
        ]
        == "rejected"
    )
    assert coordinator.consumed_object_task("cup", target.revision, coordinator.epoch) == "task-1"


def test_failed_publication_restores_staged_target_and_busy():
    coordinator = owner()
    target = stage(coordinator)
    result = coordinator.admit_object_target(
        "cup",
        target.revision,
        "a",
        coordinator.epoch,
        lambda _: {"status": "rejected", "reason": "publication_failed"},
    )
    assert result["status"] == "rejected"
    assert not coordinator.agent_busy
    assert coordinator.staged_object("cup", target.revision, "a", coordinator.epoch)
    assert coordinator.consumed_object_task("cup", target.revision, coordinator.epoch) is None


def test_restage_same_pose_creates_new_revision():
    coordinator = owner()
    first = stage(coordinator)
    coordinator.admit_object_target(
        "cup",
        first.revision,
        "a",
        coordinator.epoch,
        lambda _: {"status": "accepted", "task_id": "task-1"},
    )
    coordinator.set_agent_busy(False)
    second = stage(coordinator)
    assert second.revision > first.revision


def test_cancel_and_disconnect_never_stage():
    for disconnect in (False, True):
        coordinator = owner()
        grant = coordinator.handle(
            "a",
            InteractionRequest(
                "grab",
                "acquire",
                coordinator.epoch,
                kind="object_placement",
                object_id="cup",
                position=(1.0, 2.0, 3.0),
                orientation=(0.0, 0.0, 0.0, 1.0),
            ),
        )
        if disconnect:
            coordinator.disconnect("a")
        else:
            coordinator.handle(
                "a",
                InteractionRequest("cancel", "cancel", coordinator.epoch, lease_id=grant.lease_id),
            )
        assert coordinator.staged_object("cup", 1, "a", coordinator.epoch) is None


def test_spatial_edit_does_not_change_robot_lease_or_preview():
    coordinator = owner()
    arm = coordinator.handle(
        "b",
        InteractionRequest(
            "arm", "acquire", coordinator.epoch, kind="manipulation_planning",
            group_id="manipulator", position=(0.1, 0.0, 0.2),
            orientation=(0.0, 0.0, 0.0, 1.0),
        ),
    )
    assert arm.status == "accepted"
    robot_target = coordinator.target
    coordinator.set_agent_busy(True)
    staged = stage(coordinator)
    assert coordinator.target == robot_target
    assert coordinator.authority.lease_id == arm.lease_id
    assert coordinator.snapshot()["spatial_authority"] is None
    blocked = coordinator.admit_object_target(
        "cup", staged.revision, "a", coordinator.epoch,
        lambda _: {"status": "accepted", "task_id": "unsafe"},
    )
    assert blocked["status"] == "busy"


def test_robot_stop_keeps_spatial_edit_and_rejects_competing_editor():
    coordinator = owner()
    epoch = coordinator.epoch
    grant = coordinator.handle(
        "a",
        InteractionRequest(
            "grab", "acquire", epoch, kind="object_placement", object_id="cup",
            position=(0.1, 0.0, 0.2), orientation=(0.0, 0.0, 0.0, 1.0),
        ),
    )
    assert grant.status == "accepted"
    coordinator.stop()
    coordinator.request_manipulation_stop()
    assert coordinator.snapshot()["spatial_authority"]["lease_id"] == grant.lease_id
    assert coordinator.handle(
        "b", InteractionRequest("competing", "acquire", epoch,
                                kind="object_placement", object_id="cup"),
    ).status == "busy"
    assert coordinator.handle(
        "a", InteractionRequest("release", "release", epoch,
                                lease_id=grant.lease_id, sequence=1),
    ).status == "accepted"
    assert coordinator.target_for("object", "cup").phase == "staged"
    assert coordinator.motion_busy
