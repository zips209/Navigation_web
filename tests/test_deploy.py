import subprocess
import sys
from types import SimpleNamespace

import pytest

import deploy


@pytest.fixture
def site(tmp_path, monkeypatch):
    source = tmp_path / "source"
    runtime = tmp_path / "runtime"
    previous = tmp_path / "backup"
    scan = tmp_path / "scan.yaml"
    scan.write_text("/**:\n  ros__parameters:\n    range_min: 0.2  # metres\n    range_max: 12.0\n")
    monkeypatch.setattr(deploy, "SCAN_PARAMS", scan)
    source.mkdir()
    runtime.mkdir()
    previous.mkdir()
    runtime.chmod(0o755)
    (runtime / ".venv").mkdir()
    (runtime / ".venv" / "keep").write_text("runtime")
    for directory in (runtime, previous):
        (directory / "server.py").write_text("old")
        (directory / "server.py").chmod(0o644)
    (source / "server.py").write_text("new")
    (source / "workflow.yaml").write_text("scan_self_filter_radius_m: 0.26\n")
    (source / "client").mkdir()
    (source / "client" / "server.py").symlink_to("../server.py")
    for args in (["init", "-q"], ["add", "."],
                 ["-c", "user.name=test", "-c", "user.email=test@example.org", "commit", "-qm", "initial"]):
        subprocess.run(["git", *args], cwd=source, check=True)
    (source / "server.py").write_text("uncommitted")
    monkeypatch.setattr(deploy, "SOURCE", source)
    monkeypatch.setattr(deploy, "RUNTIME", runtime)
    state = dict(mode="ready", localized_map="map", goal=None, operation="", bridge=True, ws_connected=True)
    monkeypatch.setattr(deploy, "api", lambda endpoint: state if endpoint == "state" else {"active": False})
    run = subprocess.run
    restarts = []

    def local(args, **kwargs):
        if args[:2] == ["sudo", "rsync"]:
            args = [arg for arg in args[1:] if arg not in ("--owner", "--group", "--chown=root:root")]
        elif args == ["sudo", "systemctl", "restart", deploy.UNIT]:
            restarts.append((runtime / "server.py").read_text())
            return
        elif args == ["sudo", "-v"]:
            return
        return run(args, **kwargs)

    monkeypatch.setattr(subprocess, "run", local)
    monkeypatch.setattr(sys, "argv", ["deploy.py", "--baseline", str(previous)])
    return SimpleNamespace(path=runtime, state=state, restarts=restarts)


def test_publish_committed_files_then_detect_live_changes(site, monkeypatch):
    deploy.main()
    assert site.restarts == ["new"]
    assert "range_min: 0.26  # metres" in deploy.SCAN_PARAMS.read_text()
    assert (site.path / ".venv" / "keep").read_text() == "runtime"
    assert (site.path / "client" / "server.py").is_symlink()
    monkeypatch.setattr(sys, "argv", ["deploy.py", "--check"])
    deploy.main()
    (site.path / "server.py").write_text("edit")
    (site.path / "extra.py").touch()
    monkeypatch.setattr(sys, "argv", ["deploy.py"])
    with pytest.raises(RuntimeError, match="存在差异") as error:
        deploy.main()
    assert "server.py" in str(error.value) and "extra.py" in str(error.value)
    assert site.restarts == ["new"]


def test_active_navigation_leaves_runtime_untouched(site):
    site.state["mode"] = "navigating"
    with pytest.raises(RuntimeError, match="空闲"):
        deploy.main()
    assert site.restarts == []


def test_failed_start_restores_previous_release(site, monkeypatch):
    def api(endpoint):
        if site.restarts == ["new"]:
            raise RuntimeError("启动失败")
        return site.state if endpoint == "state" else {"active": False}

    monkeypatch.setattr(deploy, "api", api)
    with pytest.raises(RuntimeError, match="启动失败"):
        deploy.main()
    assert site.restarts == ["new", "old"]
    assert "range_min: 0.2  # metres" in deploy.SCAN_PARAMS.read_text()
    assert not (site.path / deploy.MARKER).exists()
    assert (site.path / ".venv" / "keep").read_text() == "runtime"
