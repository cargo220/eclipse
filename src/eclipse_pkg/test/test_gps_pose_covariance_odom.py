from eclipse_pkg.gps_pose_covariance_odom import apply_pose_covariance_floor


def test_apply_pose_covariance_floor_raises_small_xy_pose_covariance():
    covariance = [0.0] * 36
    covariance[0] = 0.000196
    covariance[7] = 0.000225
    covariance[14] = 0.0001

    corrected = apply_pose_covariance_floor(covariance, 0.004)

    assert corrected[0] == 0.004
    assert corrected[7] == 0.004
    assert corrected[14] == 0.0001


def test_apply_pose_covariance_floor_keeps_larger_xy_pose_covariance():
    covariance = [0.0] * 36
    covariance[0] = 0.01
    covariance[7] = 0.02

    corrected = apply_pose_covariance_floor(covariance, 0.004)

    assert corrected[0] == 0.01
    assert corrected[7] == 0.02
