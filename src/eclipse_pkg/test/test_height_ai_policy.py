from eclipse_pkg.height_ai_policy import (
    DEFAULT_CANDIDATES_MM,
    DEFAULT_STATE_FEATURES,
    OutcomeGridPolicy,
    HeightObservation,
    StubHoldPolicy,
    load_policy,
    stub_hold_policy,
    write_skeleton_checkpoint,
)


def _observation(current_down_mm=32.5):
    return HeightObservation(
        current_down_mm=current_down_mm,
        height_state="FIXED_45MM",
        stamp_sec=1.0,
        state={"ekf_speed": 0.12, "traction_efficiency": 0.9},
    )


def test_stub_hold_policy_always_holds_current_height():
    proposal = stub_hold_policy(_observation(current_down_mm=37.0))
    assert proposal.down_mm == 37.0
    assert proposal.confidence == 0.0
    assert proposal.source == "stub"


def test_stub_hold_policy_wrapper_matches_pure_function():
    observation = _observation()
    assert StubHoldPolicy().propose(observation) == stub_hold_policy(observation)


def test_load_policy_empty_model_path_returns_stub():
    policy = load_policy("")
    assert isinstance(policy, StubHoldPolicy)


def test_load_policy_missing_file_falls_back_to_stub():
    policy = load_policy("/nonexistent/path/to/a/height/model.onnx")
    assert isinstance(policy, StubHoldPolicy)


def test_load_policy_invalid_file_falls_back_to_stub(tmp_path):
    model_file = tmp_path / "height_model.bin"
    model_file.write_bytes(b"not a real checkpoint")
    policy = load_policy(str(model_file))
    assert isinstance(policy, StubHoldPolicy)


def test_skeleton_checkpoint_loads_grid_policy_and_holds_current(tmp_path):
    path = write_skeleton_checkpoint(tmp_path / "height_outcome_v1.json")
    policy = load_policy(str(path))
    assert isinstance(policy, OutcomeGridPolicy)
    observation = _observation(current_down_mm=45.0)
    proposal = policy.propose(observation)
    assert proposal.down_mm == 45.0
    assert proposal.source.startswith("model:")


def test_grid_policy_picks_higher_predicted_ekf():
    n_in = len(DEFAULT_STATE_FEATURES) + 1
    weights = [[0.0] * n_in, [0.0] * n_in]
    weights[0][-1] = 1.0
    policy = OutcomeGridPolicy(
        feature_names=DEFAULT_STATE_FEATURES,
        feature_mean=[0.0] * n_in,
        feature_scale=[1.0] * n_in,
        weights=weights,
        intercept=[0.0, 0.0],
        candidates_mm=DEFAULT_CANDIDATES_MM,
        source="test",
    )
    proposal = policy.propose(_observation(current_down_mm=30.0))
    assert proposal.down_mm == 50.0


def test_grid_policy_penalizes_ekf_drop_and_picks_least_negative():
    n_in = len(DEFAULT_STATE_FEATURES) + 1
    weights = [[0.0] * n_in, [0.0] * n_in]
    weights[0][-1] = -1.0
    policy = OutcomeGridPolicy(
        feature_names=DEFAULT_STATE_FEATURES,
        feature_mean=[0.0] * n_in,
        feature_scale=[1.0] * n_in,
        weights=weights,
        intercept=[0.0, 0.0],
        candidates_mm=DEFAULT_CANDIDATES_MM,
        source="test",
        ekf_drop_weight=1.0,
    )
    proposal = policy.propose(_observation(current_down_mm=40.0))
    assert proposal.down_mm == 20.0
