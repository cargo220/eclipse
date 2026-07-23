#!/usr/bin/env python3
"""Sync YOLO confidence threshold (default 0.3) to Jetson + optional rebuild.

  JETSON_PASSWORD='***' JETSON_HOST=172.20.10.2 \\
    python3 scripts/sync_yolo_threshold_to_jetson.py

Env: JETSON_HOST JETSON_USER JETSON_PASSWORD REMOTE_WS REBUILD
Password via env only — not stored in this file.
"""
from __future__ import annotations

import os
import sys
from pathlib import Path

try:
    import paramiko
except ImportError:
    print("need paramiko: pip install paramiko", file=sys.stderr)
    sys.exit(1)

HOST = os.environ.get("JETSON_HOST", "172.20.10.2")
USER = os.environ.get("JETSON_USER", "tars")
PASSWORD = os.environ.get("JETSON_PASSWORD", "")
REMOTE_WS = os.environ.get("REMOTE_WS", "/home/tars/eclipse-test-2")
REBUILD = os.environ.get("REBUILD", "true").lower() in ("1", "true", "yes")
LOCAL_WS = Path(__file__).resolve().parents[1]

FILES = [
    "src/eclipse_pkg/eclipse_pkg/yolo_detect_node.py",
    "src/eclipse_pkg/launch/yolo_detect.launch.py",
    "scripts/run_yolo_trt_live.sh",
    "scripts/run_jetson_description.sh",
]


def mkdir_p(sftp: paramiko.SFTPClient, remote_dir: str) -> None:
    parts = remote_dir.strip("/").split("/")
    cur = ""
    for p in parts:
        cur = f"{cur}/{p}"
        try:
            sftp.stat(cur)
        except OSError:
            sftp.mkdir(cur)


def main() -> int:
    if not PASSWORD:
        print(
            "ERROR: set JETSON_PASSWORD\n"
            "  JETSON_PASSWORD='***' JETSON_HOST=172.20.10.2 "
            "python3 scripts/sync_yolo_threshold_to_jetson.py",
            file=sys.stderr,
        )
        return 1

    print(f"local:  {LOCAL_WS}")
    print(f"remote: {USER}@{HOST}:{REMOTE_WS}")
    print(f"rebuild:{REBUILD}")
    print("change: YOLO threshold default 0.5 -> 0.3 (YOLO_THRESHOLD env)")

    transport = paramiko.Transport((HOST, 22))
    transport.connect(username=USER, password=PASSWORD)
    sftp = paramiko.SFTPClient.from_transport(transport)
    assert sftp is not None

    for rel in FILES:
        lp = LOCAL_WS / rel
        if not lp.is_file():
            print(f"ERROR: missing {lp}", file=sys.stderr)
            return 1
        rp = f"{REMOTE_WS}/{rel}"
        mkdir_p(sftp, str(Path(rp).parent))
        sftp.put(str(lp), rp)
        print(f"PUT {rel}")

    sftp.close()
    transport.close()

    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    client.connect(
        HOST,
        username=USER,
        password=PASSWORD,
        timeout=15,
        allow_agent=False,
        look_for_keys=False,
    )

    def run(cmd: str, timeout: int = 60) -> tuple[int, str, str]:
        _, stdout, stderr = client.exec_command(cmd, timeout=timeout)
        out = stdout.read().decode(errors="replace")
        err = stderr.read().decode(errors="replace")
        code = stdout.channel.recv_exit_status()
        return code, out, err

    _, out, _ = run(
        f"grep -n \"default_value='0.3'\\|YOLO_THRESHOLD\\|threshold.:\" "
        f"'{REMOTE_WS}/src/eclipse_pkg/launch/yolo_detect.launch.py' "
        f"'{REMOTE_WS}/scripts/run_yolo_trt_live.sh' | head -20"
    )
    print(out.strip() or "(verify grep empty)")

    if REBUILD:
        print("remote colcon build eclipse_pkg...")
        build = (
            f"docker run --rm --network host "
            f"-v '{REMOTE_WS}:/workspaces/eclipse-test-2' "
            f"-w /workspaces/eclipse-test-2 "
            f"eclipse-test-2:humble-yolo-trt "
            f"bash -lc 'set -e; "
            f"source /opt/ros/humble/setup.bash 2>/dev/null || "
            f"source /opt/ros/humble/install/setup.bash; "
            f"colcon build --packages-select eclipse_pkg --symlink-install; "
            f"echo BUILD_EXIT:0'"
        )
        code, out, err = run(build, timeout=360)
        print(out[-2500:] if out else "")
        if "BUILD_EXIT:0" not in out:
            print(err[-1500:], file=sys.stderr)
            client.close()
            return 1

    client.close()
    print()
    print("Done. On Jetson (threshold 0.3 default):")
    print(
        "  ENABLE_YOLO_TRT=true REBUILD_ECLIPSE_PKG=false "
        "./scripts/run_jetson_description.sh"
    )
    print("Or override: YOLO_THRESHOLD=0.3 ./scripts/run_yolo_trt_live.sh start")
    return 0


if __name__ == "__main__":
    sys.exit(main())
