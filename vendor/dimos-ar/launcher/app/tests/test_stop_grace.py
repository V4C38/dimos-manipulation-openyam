"""Shutdown grace uses fake processes and never signals real servers."""

import asyncio
import signal
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock, patch

import pytest

from app import lifespan
from armodule import Phase, ProcessManager


@pytest.mark.asyncio
@pytest.mark.parametrize("openyam_live", [False, True])
async def test_launcher_exit_preserves_only_the_live_openyam_session(openyam_live: bool) -> None:
    manager = SimpleNamespace(
        runtime=SimpleNamespace(preserve_openyam_runtime=openyam_live),
        ensure_check=AsyncMock(), stop_armodule=AsyncMock(),
    )
    instance = SimpleNamespace(state=SimpleNamespace(launcher=SimpleNamespace(manager=manager)))
    async with lifespan(instance):
        pass
    assert manager.stop_armodule.await_count == (0 if openyam_live else 1)


@pytest.mark.asyncio
async def test_live_runtime_output_survives_its_launcher_process(tmp_path: Path) -> None:
    child_script = "import time; time.sleep(.15); print('still available', flush=True)"
    launcher_script = (
        "import sys; from pathlib import Path; from process_groups import DetachedRuntimeProcess; "
        "process = DetachedRuntimeProcess([sys.executable, '-c', sys.argv[1]], "
        "cwd=Path(sys.argv[2]), env=None); print(process.output, flush=True)"
    )
    launcher = await asyncio.create_subprocess_exec(
        sys.executable, "-c", launcher_script, child_script, str(tmp_path),
        cwd=Path(__file__).resolve().parents[1], stdout=asyncio.subprocess.PIPE,
    )
    output, _ = await asyncio.wait_for(launcher.communicate(), 5)
    assert launcher.returncode == 0
    log = Path(output.decode().strip())
    try:
        async with asyncio.timeout(5):
            while "still available" not in log.read_text():
                await asyncio.sleep(.05)
    finally:
        log.unlink(missing_ok=True)


@pytest.mark.asyncio
@pytest.mark.parametrize("native_exit_code", [0, 1])
async def test_live_openyam_requires_native_reset_before_stopping_owned_runtime(
    tmp_path: Path, native_exit_code: int,
) -> None:
    mgr = ProcessManager(root=tmp_path)
    runtime = mgr.runtime
    runtime.backend.process = Mock(pid=42, returncode=None)
    runtime.backend.supported_reset_shutdown = True
    runtime.update_status(phase=Phase.RUNNING, blueprint="openyam_intent")
    mgr.dependencies.update_status(dimos_python="/bin/python")
    mgr._pids_listening = AsyncMock(return_value=[43])
    runtime._stop_children_unlocked = AsyncMock(return_value=True)
    verifier = Mock(returncode=native_exit_code, communicate=AsyncMock(return_value=(b"", b"")))

    assert runtime.preserve_openyam_runtime
    with patch("armodule.os.getpgid", return_value=42), patch(
        "armodule.asyncio.create_subprocess_exec", AsyncMock(return_value=verifier),
    ) as spawn:
        if native_exit_code:
            with pytest.raises(RuntimeError, match="Command WebXR Reset"):
                await runtime.stop_armodule()
            runtime._stop_children_unlocked.assert_not_awaited()
            assert mgr.status.phase == Phase.RUNNING
        else:
            await runtime.stop_armodule()
            runtime._stop_children_unlocked.assert_awaited_once()
        assert spawn.call_args.args[-1] == "--supported-reset-shutdown"


@pytest.mark.asyncio
async def test_live_openyam_stop_never_queries_a_replacement_listener(tmp_path: Path) -> None:
    mgr = ProcessManager(root=tmp_path)
    runtime = mgr.runtime
    runtime.backend.process = Mock(pid=42, returncode=None)
    runtime.backend.supported_reset_shutdown = True
    mgr.dependencies.update_status(dimos_python="/bin/python")
    mgr._pids_listening = AsyncMock(return_value=[43])
    with patch("armodule.os.getpgid", return_value=99), patch(
        "armodule.asyncio.create_subprocess_exec", AsyncMock(),
    ) as spawn, pytest.raises(RuntimeError, match="launcher-owned runtime"):
        await runtime.stop_armodule()
    spawn.assert_not_awaited()


@pytest.mark.asyncio
@pytest.mark.parametrize("label, grace", [("ARModule", 60.0), ("WebXR", 8.0)])
async def test_shutdown_grace(tmp_path: Path, monkeypatch, label: str, grace: float) -> None:
    monkeypatch.delenv("DIMOS_STOP_GRACE_SECONDS", raising=False)
    mgr = ProcessManager(root=tmp_path)
    proc = Mock(pid=4242, returncode=None, wait=AsyncMock())

    async def wait_for(awaitable, *, timeout):
        assert timeout == grace
        await awaitable

    def signal_group(pid, sig):
        if sig == 0:
            raise ProcessLookupError

    with patch("armodule.os.killpg", side_effect=signal_group) as killpg, patch(
        "armodule.asyncio.wait_for", wait_for
    ):
        assert await mgr.runtime._stop_one(proc, label)
    assert [call.args[1] for call in killpg.call_args_list] == [signal.SIGINT, 0]


@pytest.mark.asyncio
async def test_configurable_grace_still_forces_exit(tmp_path: Path, monkeypatch) -> None:
    monkeypatch.setenv("DIMOS_STOP_GRACE_SECONDS", "90")
    mgr = ProcessManager(root=tmp_path)
    proc = Mock(pid=4242, returncode=None, wait=AsyncMock())

    async def wait_for(awaitable, *, timeout):
        assert timeout in (90, 2)
        await awaitable
        if timeout == 90:
            raise TimeoutError

    def signal_group(pid, sig):
        if sig == 0:
            raise ProcessLookupError

    with patch("armodule.os.killpg", side_effect=signal_group) as killpg, patch(
        "armodule.asyncio.wait_for", wait_for
    ):
        await mgr.runtime._stop_one(proc, "ARModule")
    assert [call.args[1] for call in killpg.call_args_list] == [signal.SIGINT, 0, signal.SIGKILL, 0]
    assert proc.wait.await_count == 2


@pytest.mark.asyncio
async def test_cancelled_group_stop_forgets_force_stop_identity(tmp_path: Path) -> None:
    mgr = ProcessManager(root=tmp_path)
    entered = asyncio.Event()

    async def wait_for_exit() -> None:
        entered.set()
        await asyncio.Event().wait()

    proc = Mock(pid=4242, returncode=None, wait=AsyncMock(side_effect=wait_for_exit))
    with patch("armodule.os.killpg"):
        stop = asyncio.create_task(mgr.process_groups.stop(proc, "Test", 60))
        await asyncio.wait_for(entered.wait(), timeout=1)
        assert 4242 in mgr.process_groups.stopping_pids
        stop.cancel()
        with pytest.raises(asyncio.CancelledError):
            await stop

    assert 4242 not in mgr.process_groups.stopping_pids


@pytest.mark.parametrize("value", ["0", "-1", "nan", "inf", "invalid"])
def test_invalid_grace(tmp_path: Path, monkeypatch, value: str) -> None:
    monkeypatch.setenv("DIMOS_STOP_GRACE_SECONDS", value)
    with pytest.raises(ValueError):
        ProcessManager(root=tmp_path)


@pytest.mark.asyncio
async def test_force_stop_bypasses_pending_grace_lock(tmp_path: Path) -> None:
    mgr = ProcessManager(root=tmp_path)
    mgr.process_groups.stopping_pids.add(42424242)
    await mgr._lock.acquire()
    try:
        process_list = Mock(communicate=AsyncMock(return_value=(b"", b"")))
        def kill_process(pid: int, sig: int) -> None:
            if sig == 0:
                raise ProcessLookupError(pid)

        with (
            patch("armodule.os.kill", side_effect=kill_process) as kill,
            patch("armodule.asyncio.create_subprocess_exec", AsyncMock(return_value=process_list)),
        ):
            await asyncio.wait_for(mgr.stop_armodule(force=True), timeout=0.5)
        assert [call.args for call in kill.call_args_list if call.args[1] != 0] == [
            (42424242, signal.SIGKILL)
        ]
    finally:
        mgr._lock.release()


@pytest.mark.asyncio
async def test_force_stop_clears_abandoned_stopping_phase(tmp_path: Path) -> None:
    mgr = ProcessManager(root=tmp_path)
    mgr.runtime.update_status(phase=Phase.STOPPING)

    await mgr.stop_armodule(force=True)

    assert mgr.status.phase == Phase.IDLE


@pytest.mark.asyncio
async def test_force_stop_reaps_worker_after_group_leader_exits(tmp_path: Path) -> None:
    import os
    import sys

    if not Path("/proc").is_dir():
        pytest.skip("Linux process-group inspection")
    process = await asyncio.create_subprocess_exec(
        sys.executable, "-c",
        "import subprocess,sys; "
        "p=subprocess.Popen([sys.executable,'-c','import time; time.sleep(120)']); "
        "print(p.pid,flush=True)",
        stdout=asyncio.subprocess.PIPE, start_new_session=True,
    )
    assert process.stdout is not None
    worker = int(await asyncio.wait_for(process.stdout.readline(), 2))
    mgr = ProcessManager(root=tmp_path)
    mgr.process_groups.stopping_pids.add(process.pid)
    try:
        async with asyncio.timeout(2):
            while process.returncode is None:
                await asyncio.sleep(0.02)
        await asyncio.wait_for(mgr.stop_armodule(force=True), 2.5)
        await asyncio.wait_for(process.wait(), 1)
        stat = Path(f"/proc/{worker}/stat")
        assert not stat.exists() or stat.read_text().rsplit(")", 1)[1].split()[0] == "Z"
    finally:
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        await asyncio.wait_for(process.wait(), 2)


@pytest.mark.asyncio
async def test_force_stop_reaches_child_in_a_separate_session(tmp_path: Path) -> None:
    import os
    import sys
    if not Path("/proc").is_dir():
        pytest.skip("Linux process-tree inspection")
    script = "import subprocess,sys,time; p=subprocess.Popen([sys.executable,'-c','import time; time.sleep(120)'],start_new_session=True); print(p.pid,flush=True); time.sleep(120)"
    process = await asyncio.create_subprocess_exec(sys.executable, "-c", script, stdout=asyncio.subprocess.PIPE, start_new_session=True)
    assert process.stdout is not None
    child = int(await asyncio.wait_for(process.stdout.readline(), 2))
    mgr = ProcessManager(root=tmp_path)
    mgr.runtime.backend.process = process
    await mgr._lock.acquire()
    try:
        await asyncio.wait_for(mgr.stop_armodule(force=True), 2.5)
        await asyncio.wait_for(process.wait(), 1)
        stat = Path(f"/proc/{child}/stat")
        assert not stat.exists() or stat.read_text().rsplit(")", 1)[1].split()[0] == "Z"
    finally:
        mgr._lock.release()
        for pid in (child, process.pid):
            try:
                os.kill(pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
        await process.wait()
