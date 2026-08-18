"""IMU 시리얼 파싱 — 프레이밍과 각속도 평균.

배경 (2026-08-11): iahrs 드라이버는 틱마다 ``splitlines()[-1]`` 로 최신 한 줄만
집었다. 문제가 둘이었다.

1. 청크가 줄 중간에서 끊기면 그 조각이 "마지막 줄"이 되어 파싱에 실패하고 그 틱이
   통째로 버려졌다.
2. 장치 스트림(>=100Hz)을 20Hz 타이머로 받으면서 나머지 샘플을 버렸다. 절대
   orientation 은 최신값이 맞지만 **각속도는 구간 값**이라, 버리면 고주파 진동이
   저주파로 접히는 에일리어싱이 생긴다. EKF 의 imu0_config 는 yaw 각속도(index 11)
   를 융합하므로 이 노이즈가 자세 추정에 직접 들어간다.

parse_imu_lines 는 완전한 라인만 돌려주고 부분 라인은 버퍼에 남겨야 한다.
"""

from eclipse_pkg.iahrs import parse_imu_lines


def _line(gx, gy, gz):
    """자이로 3축 + 가속도 3축 + 쿼터니언 4개 = 10필드."""
    return f'{gx},{gy},{gz},0,0,9.8,1,0,0,0\n'.encode()


def test_complete_lines_are_all_returned():
    chunk = _line(1, 2, 3) + _line(4, 5, 6) + _line(7, 8, 9)
    samples, rest = parse_imu_lines(b'', chunk)
    assert len(samples) == 3
    assert rest == b''


def test_partial_line_is_carried_to_the_next_read():
    """예전 구현이 통째로 버리던 바로 그 상황."""
    samples, rest = parse_imu_lines(b'', b'1,2,3,0,0,9.8,1,0')
    assert samples == []
    assert rest == b'1,2,3,0,0,9.8,1,0'

    samples, rest = parse_imu_lines(rest, b',0,0\n')
    assert len(samples) == 1
    assert samples[0][:3] == [1.0, 2.0, 3.0]
    assert rest == b''


def test_averaging_over_a_chunk_differs_from_taking_the_latest():
    """평균과 최신값이 실제로 다른 데이터 — 에일리어싱 회귀 방지."""
    chunk = _line(0, 0, 3) + _line(0, 0, 9) + _line(0, 0, 12)
    samples, _ = parse_imu_lines(b'', chunk)
    gz = [s[2] for s in samples]
    assert sum(gz) / len(gz) == 8.0      # 평균 (드라이버가 각속도에 쓰는 값)
    assert gz[-1] == 12.0                # 최신 (orientation 에 쓰는 샘플)


def test_short_or_malformed_lines_are_skipped_not_fatal():
    chunk = b'garbage\n' + b'1,2\n' + _line(1, 2, 3)
    samples, rest = parse_imu_lines(b'', chunk)
    assert len(samples) == 1             # 필드 부족/파싱 실패한 줄은 건너뜀
    assert rest == b''


def test_runaway_buffer_without_newline_is_bounded():
    samples, rest = parse_imu_lines(b'', b'x' * 100, max_buffer=32)
    assert samples == []
    assert rest == b''


def test_overflow_keeps_the_tail_after_the_last_newline():
    noise = b'z' * 60 + b'\n' + b'1,2,3'
    samples, rest = parse_imu_lines(b'', noise, max_buffer=32)
    assert samples == []
    assert rest == b'1,2,3'
