import importlib.util
import json
import sys
from pathlib import Path


SCRIPT_PATH = (
    Path(__file__).resolve().parents[3]
    / "scripts"
    / "preflight_height_ai_capture.py"
)


def load_preflight():
    spec = importlib.util.spec_from_file_location(
        "preflight_height_ai_capture",
        SCRIPT_PATH,
    )
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def write_jsonl(path, records):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        "".join(json.dumps(record, ensure_ascii=False) + "\n" for record in records),
        encoding="utf-8",
    )


def test_preflight_ready_report_and_cli_handoff_metadata(tmp_path, monkeypatch, capsys):
    preflight = load_preflight()
    dataset_dir = tmp_path / "ai_height_policy"
    candidate = dataset_dir / "dry_run" / "height_ai_dataset_20260703_120000.jsonl"
    raw_marker = "raw-jsonl-marker-should-not-print"
    write_jsonl(
        candidate,
        [
            {
                "record_type": "state",
                "state": {
                    "cmd_v": 0.20,
                    "marker": raw_marker,
                },
            },
            {
                "record_type": "result",
                "action_id": 1,
                "outcome": {"delta_ekf_speed": 0.05},
            },
        ],
    )
    monkeypatch.setenv(preflight.ENV_ENABLE, "1")
    monkeypatch.setenv(preflight.ENV_DIR, str(dataset_dir))

    report = preflight.build_preflight_report(
        dataset_dir=dataset_dir,
        require_candidate=True,
    )

    assert report["status"] == "ready"
    assert report["blockers"] == []
    assert report["warnings"] == []
    assert report["env"][preflight.ENV_ENABLE]["ok"] is True
    assert report["env"][preflight.ENV_DIR]["ok"] is True
    assert report["output_dir"]["writable"] is True
    assert report["candidates"]["candidate_count"] == 1
    assert report["candidates"]["latest_candidate"]["path"] == str(candidate.resolve())
    assert report["candidates"]["latest_candidate"]["line_count"] == 2
    assert report["candidates"]["latest_candidate"]["size_bytes"] > 0
    assert report["candidates"]["handoff_fields"] == ["path", "size_bytes", "line_count"]
    assert report["sensitive_key_scan"]["findings"] == []
    assert report["safety_boundary"]["printed_raw_rows"] is False

    report_text = json.dumps(report, ensure_ascii=False)
    assert raw_marker not in report_text
    assert "cmd_v" not in report_text

    assert preflight.main(
        [
            "--dataset-dir",
            str(dataset_dir),
            "--require-candidate",
            "--strict",
        ]
    ) == 0
    cli_text = capsys.readouterr().out
    cli_report = json.loads(cli_text)
    assert cli_report["status"] == "ready"
    assert cli_report["candidates"]["latest_candidate"]["line_count"] == 2
    assert raw_marker not in cli_text
    assert "cmd_v" not in cli_text


def test_preflight_strict_blocks_missing_env_and_required_candidate(
    tmp_path,
    monkeypatch,
    capsys,
):
    preflight = load_preflight()
    dataset_dir = tmp_path / "ai_height_policy"
    dataset_dir.mkdir()
    monkeypatch.delenv(preflight.ENV_ENABLE, raising=False)
    monkeypatch.delenv(preflight.ENV_DIR, raising=False)

    assert preflight.main(
        [
            "--dataset-dir",
            str(dataset_dir),
            "--require-candidate",
            "--strict",
        ]
    ) == 1
    report = json.loads(capsys.readouterr().out)

    assert report["status"] == "blocked"
    assert f"{preflight.ENV_ENABLE} is not enabled" in report["blockers"]
    assert (
        f"{preflight.ENV_DIR} does not point to the checked dataset directory"
        in report["blockers"]
    )
    assert "no height AI JSONL candidate found" in report["blockers"]
    assert report["env"]["export_commands"] == [
        f"export {preflight.ENV_ENABLE}=1",
        f"export {preflight.ENV_DIR}={dataset_dir.resolve()}",
    ]
    assert report["safety_boundary"]["connected_to_ros"] is False
    assert report["safety_boundary"]["used_robot_hardware"] is False


def test_preflight_sensitive_scan_reports_category_only(tmp_path, monkeypatch, capsys):
    preflight = load_preflight()
    dataset_dir = tmp_path / "ai_height_policy"
    candidate = dataset_dir / "height_ai_dataset_20260703_130000.jsonl"
    secret_value = "do-not-print-this-token-value"
    sensitive_key = "api_token"
    write_jsonl(
        candidate,
        [
            {
                "record_type": "episode_metadata",
                "metadata": {
                    sensitive_key: secret_value,
                    "terrain": "non-private-fixture",
                },
            }
        ],
    )
    monkeypatch.setenv(preflight.ENV_ENABLE, "1")
    monkeypatch.setenv(preflight.ENV_DIR, str(dataset_dir))

    report = preflight.build_preflight_report(
        dataset_dir=dataset_dir,
        require_candidate=True,
    )
    report_text = json.dumps(report, ensure_ascii=False)

    assert report["status"] == "blocked"
    assert report["sensitive_key_scan"]["findings"] == [
        {
            "path": str(candidate.resolve()),
            "category": "credential",
            "match_count": 1,
        }
    ]
    assert "sensitive-key categories found in JSONL candidate metadata: credential" in (
        report["blockers"]
    )
    assert report["sensitive_key_scan"]["reported_raw_lines"] is False
    assert report["sensitive_key_scan"]["reported_raw_values"] is False
    assert report["sensitive_key_scan"]["reported_key_names"] is False
    assert secret_value not in report_text
    assert sensitive_key not in report_text

    assert preflight.main(
        [
            "--dataset-dir",
            str(dataset_dir),
            "--require-candidate",
            "--strict",
        ]
    ) == 1
    cli_text = capsys.readouterr().out
    assert secret_value not in cli_text
    assert sensitive_key not in cli_text
