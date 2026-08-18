"""Serial line framing for the probe sensor.

Live logs on 2026-08-11 showed ~1% of probe lines rejected as malformed
(e.g. "4,114.68,OK") because Serial.readline() with serial_timeout=0.02
returns unterminated fragments. probe_angle is a training-dataset feature, so
those dropped samples matter. extract_complete_lines() must only ever hand
back whole lines and carry the remainder forward.
"""

from eclipse_pkg.probe_sensor import extract_complete_lines


def test_whole_line_is_returned_and_buffer_emptied():
    lines, rest = extract_complete_lines(b'', b'279.1,1.364,114.68,OK\n')
    assert lines == ['279.1,1.364,114.68,OK']
    assert rest == b''


def test_split_line_is_reassembled_across_reads():
    """The exact failure mode seen on the robot: head and tail arrive apart."""
    lines, rest = extract_complete_lines(b'', b'279.1,1.36')
    assert lines == []
    assert rest == b'279.1,1.36'

    lines, rest = extract_complete_lines(rest, b'4,114.68,OK\n')
    assert lines == ['279.1,1.364,114.68,OK']
    assert rest == b''


def test_multiple_lines_in_one_chunk_are_all_returned():
    chunk = b'1,2,3,OK\n4,5,6,OK\n7,8,9,OK\n'
    lines, rest = extract_complete_lines(b'', chunk)
    assert lines == ['1,2,3,OK', '4,5,6,OK', '7,8,9,OK']
    assert rest == b''


def test_trailing_partial_after_complete_lines_is_kept():
    lines, rest = extract_complete_lines(b'', b'1,2,3,OK\n4,5')
    assert lines == ['1,2,3,OK']
    assert rest == b'4,5'


def test_crlf_is_stripped():
    lines, _ = extract_complete_lines(b'', b'1,2,3,OK\r\n')
    assert lines == ['1,2,3,OK']


def test_runaway_buffer_without_newline_is_bounded():
    """A port emitting no newline must not grow the buffer without limit."""
    lines, rest = extract_complete_lines(b'', b'x' * 50, max_buffer=16)
    assert lines == []
    assert rest == b''


def test_overflow_keeps_the_tail_after_the_last_newline():
    noise = b'y' * 30 + b'\n' + b'1,2,3'
    lines, rest = extract_complete_lines(b'', noise, max_buffer=16)
    # The oversized garbage ahead of the newline is discarded rather than
    # emitted as a bogus sample, but the fresh partial line survives.
    assert lines == []
    assert rest == b'1,2,3'
