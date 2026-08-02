"""Current-variation based odometry covariance helpers."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class CurrentCovarianceConfig:
    normal_std: float
    cov_gain: float
    terrain_samples: int
    continuous_max_cov: float
    baseline_alpha: float
    baseline_margin: float
    baseline_max_std: float
    baseline_std_step_limit: float
    baseline_min_cmd_v: float
    baseline_max_cmd_w: float
    baseline_min_wheel_speed: float
    shock_std_step: float
    shock_ratio: float
    base_cov: float
    max_cov: float


@dataclass(frozen=True)
class CurrentCovarianceState:
    baseline: float
    exceed_count: int
    rough_count: int
    shock_active: bool
    prev_avg_std: float | None
    baseline_sample_count: int


@dataclass(frozen=True)
class CurrentCovarianceResult:
    dynamic_cov: float
    current_delta: float
    current_raw_delta: float
    current_mode: str
    effective_normal_std: float
    baseline_updated: bool
    baseline_update_reason: str
    state: CurrentCovarianceState


def clamp(value, min_value, max_value):
    return max(min_value, min(value, max_value))


def apply_gps_good_wheel_covariance_floor(
    current_cov,
    gps_good,
    gps_good_cov,
    max_cov,
):
    if not gps_good:
        return current_cov
    return clamp(max(current_cov, gps_good_cov), current_cov, max_cov)


def effective_current_normal_std(baseline, normal_std, baseline_margin):
    return max(normal_std, baseline * baseline_margin)


def calculate_current_std_step(avg_std, prev_avg_std):
    if prev_avg_std is None:
        return 0.0
    return avg_std - prev_avg_std


def _maybe_update_baseline(
    avg_std,
    std_step,
    current_mode,
    samples_ready,
    cmd_v,
    cmd_w,
    wheel_odom_speed,
    state,
    config,
):
    if current_mode == "shock":
        return state, False, "shock"
    if not samples_ready:
        return state, False, "samples_not_ready"
    if abs(cmd_v) < config.baseline_min_cmd_v:
        return state, False, "cmd_v_low"
    if abs(cmd_w) >= config.baseline_max_cmd_w:
        return state, False, "cmd_w_high"
    if wheel_odom_speed < config.baseline_min_wheel_speed:
        return state, False, "wheel_speed_low"
    if abs(std_step) >= config.baseline_std_step_limit:
        return state, False, "std_step_high"
    if not math.isfinite(avg_std):
        return state, False, "avg_std_invalid"

    baseline = clamp(
        ((1.0 - config.baseline_alpha) * state.baseline)
        + (config.baseline_alpha * avg_std),
        config.normal_std,
        config.baseline_max_std,
    )
    return (
        CurrentCovarianceState(
            baseline=baseline,
            exceed_count=state.exceed_count,
            rough_count=state.rough_count,
            shock_active=state.shock_active,
            prev_avg_std=state.prev_avg_std,
            baseline_sample_count=state.baseline_sample_count + 1,
        ),
        True,
        "updated",
    )


def calculate_current_covariance(
    avg_std,
    state,
    config,
    samples_ready,
    cmd_v,
    cmd_w,
    wheel_odom_speed,
):
    """Calculate covariance and updated state from current std."""
    effective_normal_std = effective_current_normal_std(
        state.baseline,
        config.normal_std,
        config.baseline_margin,
    )
    std_step = calculate_current_std_step(avg_std, state.prev_avg_std)

    if avg_std <= config.normal_std:
        next_state = CurrentCovarianceState(
            baseline=state.baseline,
            exceed_count=0,
            rough_count=0,
            shock_active=False,
            prev_avg_std=state.prev_avg_std,
            baseline_sample_count=state.baseline_sample_count,
        )
        next_state, baseline_updated, baseline_update_reason = _maybe_update_baseline(
            avg_std,
            std_step,
            "normal",
            samples_ready,
            cmd_v,
            cmd_w,
            wheel_odom_speed,
            next_state,
            config,
        )
        next_state = CurrentCovarianceState(
            **{**next_state.__dict__, "prev_avg_std": avg_std}
        )
        return CurrentCovarianceResult(
            dynamic_cov=config.base_cov,
            current_delta=0.0,
            current_raw_delta=0.0,
            current_mode="normal",
            effective_normal_std=effective_normal_std,
            baseline_updated=baseline_updated,
            baseline_update_reason=baseline_update_reason,
            state=next_state,
        )

    rough_count = state.rough_count + 1

    if avg_std <= effective_normal_std:
        next_state = CurrentCovarianceState(
            baseline=state.baseline,
            exceed_count=0,
            rough_count=rough_count,
            shock_active=False,
            prev_avg_std=state.prev_avg_std,
            baseline_sample_count=state.baseline_sample_count,
        )
        next_state, baseline_updated, baseline_update_reason = _maybe_update_baseline(
            avg_std,
            std_step,
            "learned_normal",
            samples_ready,
            cmd_v,
            cmd_w,
            wheel_odom_speed,
            next_state,
            config,
        )
        next_state = CurrentCovarianceState(
            **{**next_state.__dict__, "prev_avg_std": avg_std}
        )
        return CurrentCovarianceResult(
            dynamic_cov=config.base_cov,
            current_delta=0.0,
            current_raw_delta=0.0,
            current_mode="learned_normal",
            effective_normal_std=effective_normal_std,
            baseline_updated=baseline_updated,
            baseline_update_reason=baseline_update_reason,
            state=next_state,
        )

    if state.exceed_count == 0:
        shock_active = (
            rough_count < config.terrain_samples
            and (
                std_step >= config.shock_std_step
                or avg_std >= effective_normal_std * config.shock_ratio
            )
        )
    else:
        shock_active = state.shock_active

    exceed_count = state.exceed_count + 1
    excess_std = avg_std - effective_normal_std
    raw_delta = (excess_std**2 * config.cov_gain) + 1.0

    if not shock_active or exceed_count >= config.terrain_samples:
        max_delta = max(config.continuous_max_cov - config.base_cov, 0.0)
        current_delta = min(raw_delta, max_delta)
        current_mode = "continuous"
    else:
        current_delta = raw_delta
        current_mode = "shock"

    next_state = CurrentCovarianceState(
        baseline=state.baseline,
        exceed_count=exceed_count,
        rough_count=rough_count,
        shock_active=shock_active,
        prev_avg_std=state.prev_avg_std,
        baseline_sample_count=state.baseline_sample_count,
    )
    next_state, baseline_updated, baseline_update_reason = _maybe_update_baseline(
        avg_std,
        std_step,
        current_mode,
        samples_ready,
        cmd_v,
        cmd_w,
        wheel_odom_speed,
        next_state,
        config,
    )
    next_state = CurrentCovarianceState(
        **{**next_state.__dict__, "prev_avg_std": avg_std}
    )
    dynamic_cov = clamp(
        config.base_cov + current_delta,
        config.base_cov,
        config.max_cov,
    )
    return CurrentCovarianceResult(
        dynamic_cov=dynamic_cov,
        current_delta=current_delta,
        current_raw_delta=raw_delta,
        current_mode=current_mode,
        effective_normal_std=effective_normal_std,
        baseline_updated=baseline_updated,
        baseline_update_reason=baseline_update_reason,
        state=next_state,
    )
