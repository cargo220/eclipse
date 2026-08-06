"""Pure helpers for TARS adaptive height recovery decisions."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class RecoverySelection:
    selected_down_mm: float  # 선택된 높이 down 거리
    selected_score: float  # 선택된 후보의 traction 점수
    selected_ekf_speed: float  # 선택된 후보의 EKF 속도
    ekf_gain: float  # 저하 기준 대비 EKF 속도 개선량
    result: str  # recovery 결과 문자열
    invalid: bool  # 후보 선택이 유효하지 않은지 여부


def recovery_candidate_down_mms(
    base_down_mm,
    max_down_mm,
    step_mm,
    max_steps,
):
    """Return the candidate down distances for a recovery cycle."""
    base_down_mm = float(base_down_mm)  # recovery 시작 기준 높이
    max_down_mm = float(max_down_mm)  # 허용 최대 down 거리
    step_mm = float(step_mm)  # 후보 사이 간격

    if math.isclose(base_down_mm, max_down_mm, abs_tol=1e-6):
        return (max_down_mm - step_mm,)

    if math.isclose(base_down_mm, max_down_mm - step_mm, abs_tol=1e-6):
        return (
            base_down_mm - step_mm,
            max_down_mm,
        )

    return tuple(
        base_down_mm + (step_mm * step)
        for step in range(1, int(max_steps) + 1)
    )


def select_recovery_candidate(
    candidates,
    base_down_mm,
    degraded_ekf_speed,
    ekf_tie_delta,
    traction_tie_delta,
):
    """Select the recovery candidate using EKF first, traction second."""
    if not candidates:
        return RecoverySelection(
            selected_down_mm=float(base_down_mm),
            selected_score=0.0,
            selected_ekf_speed=0.0,
            ekf_gain=0.0,
            result="invalid",
            invalid=True,
        )

    max_ekf_speed = max(ekf_speed for _, _, ekf_speed in candidates)  # 후보 중 최고 EKF 속도
    if max_ekf_speed <= 0.0:
        measured_down_mms = [
            down_mm
            for down_mm, _, _ in candidates
            if not math.isclose(down_mm, base_down_mm, abs_tol=1e-6)
        ]  # 기준 높이를 제외하고 실제 측정된 후보 높이들
        selected_down_mm = (
            min(measured_down_mms)
            if measured_down_mms
            else float(base_down_mm)
        )  # 유효 속도가 없을 때 유지할 높이
        return RecoverySelection(
            selected_down_mm=selected_down_mm,
            selected_score=0.0,
            selected_ekf_speed=0.0,
            ekf_gain=0.0,
            result="invalid",
            invalid=True,
        )

    ekf_tied_candidates = [
        candidate
        for candidate in candidates
        if max_ekf_speed - candidate[2] <= ekf_tie_delta
    ]  # EKF 속도 기준으로 최고 후보와 동률인 후보들
    max_tied_score = max(score for _, score, _ in ekf_tied_candidates)  # 동률 후보 중 최고 traction
    traction_tied_candidates = [
        candidate
        for candidate in candidates
        if (
            max_ekf_speed - candidate[2] <= ekf_tie_delta
            and max_tied_score - candidate[1] <= traction_tie_delta
        )
    ]  # EKF와 traction 모두 동률로 보는 후보들
    selected_down_mm, selected_score, selected_ekf_speed = min(
        traction_tied_candidates,
        key=lambda candidate: candidate[0],
    )  # 동률이면 가장 덜 내려간 후보를 선택
    ekf_gain = selected_ekf_speed - degraded_ekf_speed  # recovery 전후 EKF 속도 개선량
    result = "improved" if ekf_gain > 0.0 else "not_improved"  # 개선 여부
    return RecoverySelection(
        selected_down_mm=selected_down_mm,
        selected_score=selected_score,
        selected_ekf_speed=selected_ekf_speed,
        ekf_gain=ekf_gain,
        result=result,
        invalid=False,
    )
