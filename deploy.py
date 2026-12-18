#!/usr/bin/env python3
"""Publish one committed navigation web revision from the development checkout."""
import argparse
import json
from pathlib import Path
import re
import subprocess
import tempfile
import time
from urllib.request import urlopen

import yaml

SOURCE = Path(__file__).resolve().parent
RUNTIME = Path("/opt/bxi/bin/navigation_web")
UNIT = "bxi-navigation-web.service"
SCAN_PARAMS = Path("/opt/bxi/bxi_rc_slam/install/share/nav/config/scan_params.yaml")
MARKER = ".deployed-commit"
SYNC = ["rsync", "-rclp", "--delete", "--exclude=/.venv/", "--chmod=D755,Fgo-w"]


def export(ref, directory):
    revision = subprocess.check_output(
        ["git", "rev-parse", "--verify", "--end-of-options", ref + "^{commit}"],
        cwd=SOURCE, text=True).strip()
    directory.mkdir()
    archive = subprocess.check_output(["git", "archive", revision], cwd=SOURCE)
    subprocess.run(["tar", "-xf", "-", "-C", directory], input=archive, check=True)
    (directory / MARKER).write_text(revision + "\n")
    return revision


def sync_scan_radius(directory, *, check=False):
    workflow = directory / "workflow.yaml"
    settings = yaml.safe_load(workflow.read_text()) if workflow.exists() else {}
    # Releases predating this setting used the navigation default of 20 cm.
    radius = float(settings.get("scan_self_filter_radius_m", .20))
    original = SCAN_PARAMS.read_text()
    if yaml.safe_load(original)["/**"]["ros__parameters"]["range_min"] == radius:
        return
    if check:
        raise RuntimeError(f"导航扫描配置与发布版本存在差异，预期 range_min={radius}")
    # Preserve the navigation package's comments and all other scanner parameters.
    updated = re.sub(r"(?m)^([ \t]+range_min:[ \t]*)[^#\s]+", lambda m: m[1] + str(radius), original)
    if yaml.safe_load(updated)["/**"]["ros__parameters"]["range_min"] != radius:
        raise RuntimeError("无法更新导航扫描配置的 range_min")
    with tempfile.NamedTemporaryFile("w") as config:
        config.write(updated)
        config.flush()
        subprocess.run(["sudo", "rsync", "--checksum", "--chmod=F644", config.name, str(SCAN_PARAMS)], check=True)


def verify(directory):
    changes = subprocess.check_output(
        [*SYNC, "--dry-run", "--itemize-changes", f"{directory}/", f"{RUNTIME}/"], text=True)
    if changes:
        raise RuntimeError("运行目录与发布版本存在差异，请先核对并在源码仓库合并\n" + changes)


def api(endpoint):
    with urlopen("http://127.0.0.1:8090/api/" + endpoint, timeout=2) as response:
        return json.load(response)


def idle():
    state = api("state")
    grasp = api("table-grasp")
    if (state["mode"] not in ("idle", "ready") or state["operation"] or state["goal"]
            or grasp["active"]):
        raise RuntimeError("导航、建图或抓取尚未空闲")
    return state["localized_map"]


def install(directory, localized_map):
    subprocess.run(["sudo", *SYNC, "--owner", "--group", "--chown=root:root",
                    f"{directory}/", f"{RUNTIME}/"], check=True)
    verify(directory)
    sync_scan_radius(directory)
    subprocess.run(["sudo", "systemctl", "restart", UNIT], check=True)
    deadline = time.monotonic() + 20
    while time.monotonic() < deadline:
        try:
            state = api("state")
            if (state["bridge"] and state["ws_connected"]
                    and (not localized_map or state["localized_map"] == localized_map)):
                api("table-grasp")
                return
        except OSError:
            pass
        time.sleep(.5)
    raise RuntimeError("网页、导航连接或地图定位未恢复")


def publish(previous, target):
    verify(previous)
    subprocess.run(["sudo", "-v"], check=True)
    localized_map = idle()
    try:
        install(target, localized_map)
    except (Exception, KeyboardInterrupt):
        print("发布失败，正在恢复上一版", flush=True)
        install(previous, localized_map)
        raise


def main():
    parser = argparse.ArgumentParser(description="核对或发布导航网页的 Git 版本")
    parser.add_argument("--check", action="store_true", help="只核对运行目录及已发布提交")
    parser.add_argument("--baseline", type=Path, help="首次接管时已复核的原运行目录备份")
    parser.add_argument("revision", nargs="?", default="HEAD", help="要发布的提交，默认 HEAD")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as temp:
        previous = Path(temp) / "previous"
        target = Path(temp) / "target"
        marker = RUNTIME / MARKER
        if marker.exists():
            old = export(marker.read_text().strip(), previous)
            print("已发布提交", old, flush=True)
            if args.check:
                verify(previous)
                sync_scan_radius(previous, check=True)
                print("运行目录校验通过")
                return
        elif args.baseline and not args.check and args.baseline.resolve() != RUNTIME.resolve():
            previous = args.baseline
        else:
            raise SystemExit("未发现发布记录，请先核对并备份原运行目录")
        new = export(args.revision, target)
        publish(previous, target)
        print("已发布并验证", new)


if __name__ == "__main__":
    try:
        main()
    except RuntimeError as error:
        raise SystemExit(str(error))
