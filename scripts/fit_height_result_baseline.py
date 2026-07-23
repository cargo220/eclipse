#!/usr/bin/env python3
"""Fit a tiny offline result-prediction baseline from a LeRobot dataset.

This script is intentionally bounded to dataset smoke validation. It loads a
local converted dataset through LeRobotDataset, builds
observation.state + action features, and fits a deterministic linear baseline
for next.outcome. It does not import ROS, connect to robot hardware, download
models, or train a LeRobot policy.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any


INPUT_FEATURE_KEYS = ("observation.state", "action")
TARGET_FEATURE_KEY = "next.outcome"
LOCAL_DEPENDENCY_DIRS = (".venv-lerobot-dataset-site", ".venv-lerobot-full-site")


@dataclass(frozen=True)
class BaselineSummary:
    dataset_root: str
    repo_id: str
    frame_count: int
    episode_count: int
    split_rule: str
    eval_fraction: float
    train_frame_count: int
    eval_frame_count: int
    input_feature_keys: list[str]
    target_feature_key: str
    input_shape: list[int]
    target_shape: list[int]
    prediction_shape: list[int]
    first_episode_metadata: dict[str, Any]
    train_mse: float
    eval_mse: float
    first_target: list[float]
    first_prediction: list[float]


@dataclass(frozen=True)
class BaselineComparisonEntry:
    name: str
    train_mse: float
    eval_mse: float
    train_mse_is_finite: bool
    eval_mse_is_finite: bool
    prediction_shape: list[int]
    first_prediction: list[float]


@dataclass(frozen=True)
class BaselineComparisonSummary:
    dataset_root: str
    repo_id: str
    frame_count: int
    episode_count: int
    split_rule: str
    eval_fraction: float
    train_frame_count: int
    eval_frame_count: int
    input_feature_keys: list[str]
    target_feature_key: str
    input_shape: list[int]
    target_shape: list[int]
    first_episode_metadata: dict[str, Any]
    baselines: dict[str, BaselineComparisonEntry]
    best_eval_baseline: str


@dataclass(frozen=True)
class TrainEvalSplit:
    train_indices: list[int]
    eval_indices: list[int]
    rule: str


def repo_root() -> Path:
    return Path(__file__).resolve().parents[1]


def add_local_dependency_paths(root: Path | None = None) -> None:
    root = root or repo_root()
    for dirname in LOCAL_DEPENDENCY_DIRS:
        path = root / dirname
        if path.exists() and str(path) not in sys.path:
            sys.path.insert(0, str(path))


def load_lerobot_dataset(dataset_root: Path, repo_id: str) -> Any:
    add_local_dependency_paths()
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    return LeRobotDataset(
        repo_id=repo_id,
        root=dataset_root,
        download_videos=False,
    )


def tensor_1d(value: Any, torch: Any) -> Any:
    if hasattr(value, "detach"):
        return value.detach().to(dtype=torch.float32).flatten().cpu()
    return torch.as_tensor(value, dtype=torch.float32).flatten()


def build_supervised_tensors(dataset: Any) -> tuple[Any, Any]:
    add_local_dependency_paths()
    import torch

    inputs = []
    targets = []
    for index in range(len(dataset)):
        item = dataset[index]
        state = tensor_1d(item["observation.state"], torch)
        action = tensor_1d(item["action"], torch)
        target = tensor_1d(item[TARGET_FEATURE_KEY], torch)
        inputs.append(torch.cat([state, action]))
        targets.append(target)
    if not inputs:
        raise ValueError("dataset has no frames")
    return torch.stack(inputs), torch.stack(targets)


def deterministic_train_eval_split(
    frame_count: int,
    eval_fraction: float = 0.2,
) -> TrainEvalSplit:
    if frame_count < 2:
        raise ValueError("train/eval split requires at least 2 frames")
    if not 0.0 < eval_fraction < 1.0:
        raise ValueError("eval_fraction must be between 0 and 1")
    eval_count = max(1, int(round(frame_count * eval_fraction)))
    eval_count = min(eval_count, frame_count - 1)
    train_count = frame_count - eval_count
    if train_count < 1 or eval_count < 1:
        raise ValueError("train/eval split requires at least 1 train and 1 eval frame")
    return TrainEvalSplit(
        train_indices=list(range(train_count)),
        eval_indices=list(range(train_count, frame_count)),
        rule="chronological_tail_holdout",
    )


def design_matrix(inputs: Any) -> Any:
    add_local_dependency_paths()
    import torch

    return torch.cat(
        [
            inputs.to(dtype=torch.float64),
            torch.ones((inputs.shape[0], 1), dtype=torch.float64),
        ],
        dim=1,
    )


def fit_ridge_linear_weights(inputs: Any, targets: Any, ridge: float = 1e-6) -> Any:
    add_local_dependency_paths()
    import torch

    if ridge < 0.0:
        raise ValueError("ridge must be >= 0")
    design = design_matrix(inputs)
    target_matrix = targets.to(dtype=torch.float64)
    if ridge == 0.0:
        return torch.linalg.lstsq(design, target_matrix).solution
    regularizer = torch.eye(design.shape[1], dtype=torch.float64) * float(ridge)
    regularizer[-1, -1] = 0.0
    return torch.linalg.solve(
        design.T @ design + regularizer,
        design.T @ target_matrix,
    )


def predict_ridge_linear(inputs: Any, weights: Any) -> Any:
    add_local_dependency_paths()

    return (design_matrix(inputs) @ weights).to(dtype=inputs.dtype)


def mean_squared_error(predictions: Any, targets: Any) -> float:
    add_local_dependency_paths()
    import torch

    mse = torch.mean((predictions - targets.to(dtype=torch.float32)) ** 2)
    if not torch.isfinite(mse):
        raise ValueError("baseline produced a non-finite loss")
    return float(mse.item())


def fit_ridge_linear_baseline(inputs: Any, targets: Any, ridge: float = 1e-6) -> tuple[Any, float]:
    weights = fit_ridge_linear_weights(inputs, targets, ridge=ridge)
    predictions = predict_ridge_linear(inputs, weights)
    return predictions, mean_squared_error(predictions, targets)


def zero_predictor(targets: Any) -> Any:
    add_local_dependency_paths()
    import torch

    return torch.zeros_like(targets, dtype=torch.float32)


def previous_outcome_predictor(targets: Any) -> Any:
    add_local_dependency_paths()
    import torch

    predictions = torch.zeros_like(targets, dtype=torch.float32)
    if targets.shape[0] > 1:
        predictions[1:] = targets[:-1].to(dtype=torch.float32)
    return predictions


def comparison_entry(
    name: str,
    predictions: Any,
    targets: Any,
    split: TrainEvalSplit,
) -> BaselineComparisonEntry:
    train_mse = mean_squared_error(predictions[split.train_indices], targets[split.train_indices])
    eval_mse = mean_squared_error(predictions[split.eval_indices], targets[split.eval_indices])
    return BaselineComparisonEntry(
        name=name,
        train_mse=train_mse,
        eval_mse=eval_mse,
        train_mse_is_finite=math.isfinite(train_mse),
        eval_mse_is_finite=math.isfinite(eval_mse),
        prediction_shape=list(predictions.shape),
        first_prediction=[float(value) for value in predictions[0].tolist()],
    )


def json_plain_value(value: Any) -> Any:
    if hasattr(value, "item"):
        try:
            return value.item()
        except ValueError:
            pass
    if isinstance(value, (str, int, float, bool)) or value is None:
        return value
    if isinstance(value, list):
        return [json_plain_value(item) for item in value]
    return str(value)


def first_episode_metadata(dataset: Any) -> dict[str, Any]:
    episodes = getattr(getattr(dataset, "meta", None), "episodes", [])
    if not episodes:
        return {}
    episode = episodes[0]
    keys = (
        "episode_index",
        "episode_source",
        "source_episode_id",
        "source_run_id",
        "length",
    )
    return {
        key: json_plain_value(episode.get(key))
        for key in keys
        if key in episode
    }


def fit_height_result_baseline(
    dataset_root: Path,
    repo_id: str = "tars/height-ai-result-baseline",
    ridge: float = 1e-6,
    eval_fraction: float = 0.2,
) -> BaselineSummary:
    dataset = load_lerobot_dataset(dataset_root=dataset_root, repo_id=repo_id)
    inputs, targets = build_supervised_tensors(dataset)
    split = deterministic_train_eval_split(
        frame_count=int(inputs.shape[0]),
        eval_fraction=eval_fraction,
    )
    train_inputs = inputs[split.train_indices]
    train_targets = targets[split.train_indices]
    weights = fit_ridge_linear_weights(train_inputs, train_targets, ridge=ridge)
    predictions = predict_ridge_linear(inputs, weights)
    train_mse = mean_squared_error(predictions[split.train_indices], train_targets)
    eval_mse = mean_squared_error(predictions[split.eval_indices], targets[split.eval_indices])
    episode_count = int(getattr(dataset, "num_episodes", 0))
    return BaselineSummary(
        dataset_root=str(dataset_root),
        repo_id=repo_id,
        frame_count=int(len(dataset)),
        episode_count=episode_count,
        split_rule=split.rule,
        eval_fraction=float(eval_fraction),
        train_frame_count=len(split.train_indices),
        eval_frame_count=len(split.eval_indices),
        input_feature_keys=list(INPUT_FEATURE_KEYS),
        target_feature_key=TARGET_FEATURE_KEY,
        input_shape=list(inputs.shape),
        target_shape=list(targets.shape),
        prediction_shape=list(predictions.shape),
        first_episode_metadata=first_episode_metadata(dataset),
        train_mse=train_mse,
        eval_mse=eval_mse,
        first_target=[float(value) for value in targets[0].tolist()],
        first_prediction=[float(value) for value in predictions[0].tolist()],
    )


def compare_height_result_baselines(
    dataset_root: Path,
    repo_id: str = "tars/height-ai-baseline-comparison",
    ridge: float = 1e-6,
    eval_fraction: float = 0.2,
) -> BaselineComparisonSummary:
    dataset = load_lerobot_dataset(dataset_root=dataset_root, repo_id=repo_id)
    inputs, targets = build_supervised_tensors(dataset)
    split = deterministic_train_eval_split(
        frame_count=int(inputs.shape[0]),
        eval_fraction=eval_fraction,
    )
    train_inputs = inputs[split.train_indices]
    train_targets = targets[split.train_indices]
    ridge_weights = fit_ridge_linear_weights(train_inputs, train_targets, ridge=ridge)
    ridge_predictions = predict_ridge_linear(inputs, ridge_weights)
    baseline_predictions = {
        "zero_predictor": zero_predictor(targets),
        "previous_outcome_predictor": previous_outcome_predictor(targets),
        "ridge_predictor": ridge_predictions,
    }
    baselines = {
        name: comparison_entry(name, predictions, targets, split)
        for name, predictions in baseline_predictions.items()
    }
    best_eval_baseline = min(
        baselines,
        key=lambda name: baselines[name].eval_mse,
    )
    return BaselineComparisonSummary(
        dataset_root=str(dataset_root),
        repo_id=repo_id,
        frame_count=int(len(dataset)),
        episode_count=int(getattr(dataset, "num_episodes", 0)),
        split_rule=split.rule,
        eval_fraction=float(eval_fraction),
        train_frame_count=len(split.train_indices),
        eval_frame_count=len(split.eval_indices),
        input_feature_keys=list(INPUT_FEATURE_KEYS),
        target_feature_key=TARGET_FEATURE_KEY,
        input_shape=list(inputs.shape),
        target_shape=list(targets.shape),
        first_episode_metadata=first_episode_metadata(dataset),
        baselines=baselines,
        best_eval_baseline=best_eval_baseline,
    )


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset_root", type=Path, help="Path to a converted LeRobot dataset root")
    parser.add_argument("--repo-id", default="tars/height-ai-result-baseline")
    parser.add_argument("--ridge", type=float, default=1e-6)
    parser.add_argument("--eval-fraction", type=float, default=0.2)
    parser.add_argument(
        "--compare",
        action="store_true",
        help="Report zero, previous-outcome, and ridge baseline metrics.",
    )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    if args.compare:
        summary = compare_height_result_baselines(
            dataset_root=args.dataset_root,
            repo_id=args.repo_id,
            ridge=args.ridge,
            eval_fraction=args.eval_fraction,
        )
    else:
        summary = fit_height_result_baseline(
            dataset_root=args.dataset_root,
            repo_id=args.repo_id,
            ridge=args.ridge,
            eval_fraction=args.eval_fraction,
        )
    print(json.dumps(asdict(summary), indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
