#!/usr/bin/env python3
"""Preflight checks for TARS height AI field-capture handoff.

The report is aggregate metadata only. It does not launch ROS, touch robot
hardware, move dataset files, train policies, download assets, or print raw
JSONL rows.
"""

from __future__ import annotations

import argparse
import json
import os
import re
from pathlib import Path
from typing import Any, Mapping


REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_DATASET_DIR = REPO_ROOT / "datasets" / "ai_height_policy"
DEFAULT_LOG_PATTERN = "height_ai_dataset_*.jsonl"
ENV_ENABLE = "TARS_AI_DATASET_LOG"
ENV_DIR = "TARS_AI_DATASET_DIR"
PREFLIGHT_VERSION = "height-ai-field-capture-preflight-v0"

SENSITIVE_KEY_CATEGORIES = {
    "credential": (
        "api_key",
        "apikey",
        "authorization",
        "bearer",
        "client_secret",
        "password",
        "passwd",
        "private_key",
        "refresh_token",
        "secret",
        "token",
    ),
    "personal_contact": (
        "email",
        "phone",
        "student_id",
    ),
}


def env_enabled(value: str | None) -> bool:
    if value is None:
        return False
    return value.strip().lower() in {"1", "true", "yes", "on"}


def safe_resolve(path: Path) -> Path:
    return path.expanduser().resolve()


def count_lines(path: Path) -> int:
    with path.open("rb") as handle:
        return sum(1 for _line in handle)


def output_dir_report(dataset_dir: Path, create_dir: bool) -> tuple[dict[str, Any], list[str]]:
    blockers: list[str] = []
    created = False
    create_error_type = None

    if create_dir and not dataset_dir.exists():
        try:
            dataset_dir.mkdir(parents=True, exist_ok=True)
            created = True
        except OSError as exc:
            create_error_type = exc.__class__.__name__
            blockers.append("dataset output directory could not be created")

    exists = dataset_dir.exists()
    is_dir = dataset_dir.is_dir()
    writable = bool(exists and is_dir and os.access(dataset_dir, os.W_OK))

    if not exists:
        blockers.append("dataset output directory does not exist")
    elif not is_dir:
        blockers.append("dataset output path is not a directory")
    elif not writable:
        blockers.append("dataset output directory is not writable")

    return (
        {
            "path": str(dataset_dir),
            "exists": exists,
            "is_dir": is_dir,
            "writable": writable,
            "create_requested": create_dir,
            "created": created,
            "create_error_type": create_error_type,
        },
        blockers,
    )


def env_report(dataset_dir: Path, environ: Mapping[str, str]) -> tuple[dict[str, Any], list[str]]:
    blockers: list[str] = []
    log_value = environ.get(ENV_ENABLE)
    dir_value = environ.get(ENV_DIR)
    log_ok = env_enabled(log_value)

    if dir_value:
        dir_resolved = str(safe_resolve(Path(dir_value)))
        dir_ok = dir_resolved == str(dataset_dir)
    else:
        dir_resolved = None
        dir_ok = False

    if not log_ok:
        blockers.append(f"{ENV_ENABLE} is not enabled")
    if not dir_ok:
        blockers.append(f"{ENV_DIR} does not point to the checked dataset directory")

    return (
        {
            ENV_ENABLE: {
                "value": log_value,
                "expected": "1",
                "ok": log_ok,
            },
            ENV_DIR: {
                "value": dir_value,
                "resolved_value": dir_resolved,
                "expected": str(dataset_dir),
                "ok": dir_ok,
            },
            "export_commands": [
                f"export {ENV_ENABLE}=1",
                f"export {ENV_DIR}={dataset_dir}",
            ],
        },
        blockers,
    )


def find_candidates(dataset_dir: Path, log_pattern: str) -> list[Path]:
    if not dataset_dir.exists() or not dataset_dir.is_dir():
        return []
    candidates = [
        path
        for path in dataset_dir.rglob(log_pattern)
        if path.is_file()
    ]
    return sorted(candidates, key=lambda path: (path.stat().st_mtime, str(path)))


def candidate_metadata(path: Path) -> dict[str, Any]:
    stat = path.stat()
    return {
        "path": str(path),
        "size_bytes": stat.st_size,
        "line_count": count_lines(path),
        "mtime_sec": stat.st_mtime,
    }


def candidate_report(
    candidates: list[Path],
    require_candidate: bool,
) -> tuple[dict[str, Any], list[str], list[str]]:
    blockers: list[str] = []
    warnings: list[str] = []
    latest = candidates[-1] if candidates else None
    latest_metadata = None

    if latest is None:
        if require_candidate:
            blockers.append("no height AI JSONL candidate found")
        else:
            warnings.append("no height AI JSONL candidate found yet")
    else:
        try:
            latest_metadata = candidate_metadata(latest)
        except OSError as exc:
            latest_metadata = {
                "path": str(latest),
                "read_error_type": exc.__class__.__name__,
            }
            blockers.append("latest height AI JSONL candidate metadata could not be read")
        else:
            if latest_metadata["line_count"] == 0:
                blockers.append("latest height AI JSONL candidate has zero lines")

    return (
        {
            "log_pattern": DEFAULT_LOG_PATTERN,
            "candidate_count": len(candidates),
            "latest_candidate": latest_metadata,
            "required": require_candidate,
            "handoff_fields": [
                "path",
                "size_bytes",
                "line_count",
            ],
        },
        blockers,
        warnings,
    )


def iter_json_keys(value: Any) -> list[str]:
    keys: list[str] = []
    if isinstance(value, dict):
        for key, nested in value.items():
            keys.append(str(key))
            keys.extend(iter_json_keys(nested))
    elif isinstance(value, list):
        for item in value:
            keys.extend(iter_json_keys(item))
    return keys


def category_for_key(key: str) -> str | None:
    normalized = re.sub(r"[^a-z0-9_]+", "_", key.lower())
    for category, patterns in SENSITIVE_KEY_CATEGORIES.items():
        if any(pattern in normalized for pattern in patterns):
            return category
    return None


def scan_sensitive_keys(paths: list[Path]) -> dict[str, Any]:
    category_counts_by_path: dict[tuple[str, str], int] = {}
    checked_files = 0
    unreadable_files: list[dict[str, str]] = []
    invalid_json_lines = 0

    for path in paths:
        checked_files += 1
        try:
            with path.open("r", encoding="utf-8") as handle:
                for line in handle:
                    stripped = line.strip()
                    if not stripped:
                        continue
                    try:
                        payload = json.loads(stripped)
                    except json.JSONDecodeError:
                        invalid_json_lines += 1
                        continue
                    for key in iter_json_keys(payload):
                        category = category_for_key(key)
                        if category is None:
                            continue
                        report_key = (str(path), category)
                        category_counts_by_path[report_key] = (
                            category_counts_by_path.get(report_key, 0) + 1
                        )
        except OSError as exc:
            unreadable_files.append(
                {
                    "path": str(path),
                    "read_error_type": exc.__class__.__name__,
                }
            )

    findings = [
        {
            "path": path,
            "category": category,
            "match_count": match_count,
        }
        for (path, category), match_count in sorted(category_counts_by_path.items())
    ]
    return {
        "checked_files": checked_files,
        "findings": findings,
        "unreadable_files": unreadable_files,
        "invalid_json_lines": invalid_json_lines,
        "reported_raw_lines": False,
        "reported_raw_values": False,
        "reported_key_names": False,
    }


def pre_capture_checklist(dataset_dir: Path) -> list[str]:
    return [
        f"export {ENV_ENABLE}=1",
        f"export {ENV_DIR}={dataset_dir}",
        (
            "python3 scripts/preflight_height_ai_capture.py "
            "--create-dir --strict"
        ),
        (
            "after approved real capture: python3 "
            "scripts/preflight_height_ai_capture.py --strict --require-candidate"
        ),
        "handoff to Codex: path, size_bytes, line_count only",
    ]


def status_from(blockers: list[str], warnings: list[str]) -> str:
    if blockers:
        return "blocked"
    if warnings:
        return "warning"
    return "ready"


def build_preflight_report(
    dataset_dir: Path,
    create_dir: bool = False,
    log_pattern: str = DEFAULT_LOG_PATTERN,
    require_candidate: bool = False,
    scan_all_candidates: bool = False,
    environ: Mapping[str, str] | None = None,
) -> dict[str, Any]:
    dataset_dir = safe_resolve(dataset_dir)
    environ = os.environ if environ is None else environ

    blockers: list[str] = []
    warnings: list[str] = []
    env, env_blockers = env_report(dataset_dir, environ)
    output_dir, output_blockers = output_dir_report(dataset_dir, create_dir)
    blockers.extend(env_blockers)
    blockers.extend(output_blockers)

    candidates = find_candidates(dataset_dir, log_pattern)
    candidates_report, candidate_blockers, candidate_warnings = candidate_report(
        candidates,
        require_candidate=require_candidate,
    )
    candidates_report["log_pattern"] = log_pattern
    blockers.extend(candidate_blockers)
    warnings.extend(candidate_warnings)

    if scan_all_candidates:
        paths_to_scan = candidates
        scan_scope = "all_candidates"
    else:
        paths_to_scan = candidates[-1:] if candidates else []
        scan_scope = "latest_candidate"
    sensitive_scan = scan_sensitive_keys(paths_to_scan)
    if sensitive_scan["unreadable_files"]:
        blockers.append("one or more JSONL candidates could not be scanned for sensitive keys")
    if sensitive_scan["findings"]:
        categories = sorted({item["category"] for item in sensitive_scan["findings"]})
        blockers.append(
            "sensitive-key categories found in JSONL candidate metadata: "
            + ", ".join(categories)
        )

    return {
        "preflight_version": PREFLIGHT_VERSION,
        "status": status_from(blockers, warnings),
        "blockers": blockers,
        "warnings": warnings,
        "dataset_dir": str(dataset_dir),
        "env": env,
        "output_dir": output_dir,
        "candidates": candidates_report,
        "sensitive_key_scan": {
            "scan_scope": scan_scope,
            **sensitive_scan,
        },
        "checklist": pre_capture_checklist(dataset_dir),
        "handoff": {
            "give_codex": [
                "latest_candidate.path",
                "latest_candidate.size_bytes",
                "latest_candidate.line_count",
            ],
            "do_not_give_codex": [
                "raw JSONL rows",
                "secret values",
                "private keys",
                "tokens",
            ],
        },
        "safety_boundary": {
            "stored_raw_rows": False,
            "printed_raw_rows": False,
            "printed_raw_values": False,
            "connected_to_ros": False,
            "used_robot_hardware": False,
            "trained_policy": False,
            "downloaded_model": False,
        },
    }


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--dataset-dir",
        type=Path,
        default=DEFAULT_DATASET_DIR,
        help="Directory where height_ai_dataset_*.jsonl files will be written.",
    )
    parser.add_argument(
        "--log-pattern",
        default=DEFAULT_LOG_PATTERN,
        help="JSONL filename pattern to inspect recursively under --dataset-dir.",
    )
    parser.add_argument(
        "--create-dir",
        action="store_true",
        help="Create --dataset-dir if it does not already exist.",
    )
    parser.add_argument(
        "--require-candidate",
        action="store_true",
        help="Treat a missing height_ai_dataset_*.jsonl file as a blocker.",
    )
    parser.add_argument(
        "--scan-all-candidates",
        action="store_true",
        help="Scan all matching JSONL candidates for sensitive-key categories.",
    )
    parser.add_argument(
        "--strict",
        action="store_true",
        help="Exit nonzero when the report status is blocked.",
    )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    report = build_preflight_report(
        dataset_dir=args.dataset_dir,
        create_dir=args.create_dir,
        log_pattern=args.log_pattern,
        require_candidate=args.require_candidate,
        scan_all_candidates=args.scan_all_candidates,
    )
    print(json.dumps(report, ensure_ascii=False, indent=2, sort_keys=True))
    if args.strict and report["status"] == "blocked":
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
