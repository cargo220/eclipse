"""Guard the train/serve contract for the in-process height policy.

eclipse_test_controller.height_ai_observation() feeds the live policy, while
eclipse_ai_controller.height_ai_state_snapshot() is what the training JSONL
records. If those two ever disagree on a key NAME, a model trained on the
recorded data would silently read the wrong feature at inference time —
exactly the class of defect that produced three of the five P0 findings in
the 2026-08-10 AI-stack review. These tests fail loudly on such drift.

Both methods are read via the AST rather than by importing the modules,
because eclipse_test_controller.__init__ opens the Dynamixel serial port and
cannot be constructed off-robot (same constraint the other controller tests
work around with fake-self objects).
"""

import ast
from pathlib import Path


PKG_ROOT = Path(__file__).resolve().parents[1] / "eclipse_pkg"
CONTROLLER_PATH = PKG_ROOT / "eclipse_test_controller.py"
AI_CONTROLLER_PATH = PKG_ROOT / "eclipse_ai_controller.py"


def _returned_dict_keys(path, func_name):
    """Collect the string keys of the dict literal a method returns."""
    tree = ast.parse(path.read_text(encoding="utf-8"))
    for node in ast.walk(tree):
        if isinstance(node, ast.FunctionDef) and node.name == func_name:
            for inner in ast.walk(node):
                if isinstance(inner, ast.Return) and isinstance(
                    inner.value, ast.Dict
                ):
                    return {
                        k.value
                        for k in inner.value.keys
                        if isinstance(k, ast.Constant)
                        and isinstance(k.value, str)
                    }
    raise AssertionError(f"{func_name} with a dict return not found in {path}")


def test_observation_keys_are_a_subset_of_the_training_snapshot():
    live = _returned_dict_keys(CONTROLLER_PATH, "height_ai_observation")
    recorded = _returned_dict_keys(
        AI_CONTROLLER_PATH, "height_ai_state_snapshot"
    )
    unknown = live - recorded
    assert not unknown, (
        "height_ai_observation() emits keys the training snapshot never "
        f"records, so a model could never have learned them: {sorted(unknown)}"
    )


def test_observation_covers_the_signal_bearing_snapshot_keys():
    """The live observation must carry the features that actually vary.

    The 2026-08-11 dataset audit measured which recorded features carry any
    signal at all: of the 45-dim schema, 20 are always missing and 9 are
    constant. Probe keys were added later so a serve-time predictor can
    use the same contact/angle names the JSONL records.
    """
    live = _returned_dict_keys(CONTROLLER_PATH, "height_ai_observation")
    required = {
        "cmd_v",
        "height_current_down_mm",
        "ekf_speed",
        "wheel_odom_speed",
        "traction_efficiency",
        "probe_angle",
        "probe_contact_detected",
        "current_std_l",
        "current_std_r",
        "current_std_avg",
        "current_std_exceed_count",
        "current_rough_count",
        "current_shock_active",
        "current_std_baseline",
        "current_baseline_sample_count",
    }
    missing = required - live
    assert not missing, (
        f"height_ai_observation() dropped signal-bearing features: "
        f"{sorted(missing)}"
    )


def test_height_ai_node_is_gone():
    """The standalone node must not come back without revisiting the decision.

    It measured 8.6% of a core on 2026-08-11 while computing nothing, which is
    why inference moved in-process. Re-adding it should be a deliberate act.
    """
    assert not (PKG_ROOT / "height_ai_node.py").exists(), (
        "height_ai_node.py is back; in-process inference was chosen on "
        "2026-08-11 after measuring its cost (see tars.yaml CPU/LOAD PROFILE)"
    )
