from eclipse_pkg.gps_fix_gate_node import gate_should_pass


def test_gate_should_pass_blocks_before_calibration_done():
    assert gate_should_pass(gate_open=False) is False


def test_gate_should_pass_forwards_after_calibration_done():
    assert gate_should_pass(gate_open=True) is True
