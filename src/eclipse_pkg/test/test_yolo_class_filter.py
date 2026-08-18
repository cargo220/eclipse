from eclipse_pkg.yolo_class_filter import (
    BOX_BGR_OTHER,
    BOX_BGR_PERSON,
    BOX_BGR_SHELL,
    class_name_allowed,
    debug_box_bgr,
    debug_box_label,
    names_from_override,
    parse_class_csv,
    parse_class_thresholds,
    parse_ordered_class_csv,
    predict_conf_floor,
    resolve_predict_class_ids,
    score_meets_threshold,
    unmatched_allowed_names,
)

_COCO_HEAD = {0: 'person', 1: 'bicycle', 2: 'car'}
_MERGED5 = {0: 'person', 1: 'shell'}


def test_override_person_shell_maps_both_ids():
    names = names_from_override(['person', 'shell'])
    assert names == _MERGED5
    ids = resolve_predict_class_ids(names, ['person', 'shell'], [])
    assert ids == [0, 1]


def test_coco_fallback_plus_allowed_shell_is_unmatched():
    ids = resolve_predict_class_ids(_COCO_HEAD, ['person', 'shell'], [])
    assert ids == [0]
    missing = unmatched_allowed_names(_COCO_HEAD, ['person', 'shell'])
    assert missing == ['shell']


def test_override_empty_is_none():
    assert names_from_override([]) is None
    assert names_from_override(['', '  ']) is None


def test_class_ok_drops_shell_when_allowed_person_only():
    assert class_name_allowed('person', ['person'], []) is True
    assert class_name_allowed('shell', ['person'], []) is False
    assert class_name_allowed('shell', ['person', 'shell'], []) is True


def test_denied_wins_over_allowed():
    assert class_name_allowed('person', ['person'], ['person']) is False


def test_no_filter_returns_none_class_ids():
    assert resolve_predict_class_ids(_MERGED5, [], []) is None


def test_debug_colors_differ_and_person_is_not_plain_green():
    person = debug_box_bgr('person')
    shell = debug_box_bgr('shell')
    unknown = debug_box_bgr('bicycle')
    assert person == BOX_BGR_PERSON
    assert shell == BOX_BGR_SHELL
    assert unknown == BOX_BGR_OTHER
    assert person != shell
    assert person != (0, 255, 0)
    assert shell != (0, 255, 0)


def test_debug_label_keeps_class_name():
    assert debug_box_label('shell', 0.73) == 'shell 0.73'
    assert 'bicycle' not in debug_box_label('shell', 0.5)


def test_parse_csv_helpers():
    assert parse_class_csv('Person, shell') == {'person', 'shell'}
    assert parse_ordered_class_csv('person,shell') == ['person', 'shell']
    assert parse_ordered_class_csv('') == []


def test_class_thresholds_person_harder_than_shell():
    cuts = parse_class_thresholds('person:0.65,shell:0.3')
    assert cuts == {'person': 0.65, 'shell': 0.3}
    assert predict_conf_floor(0.4, cuts) == 0.3
    assert score_meets_threshold('person', 0.50, 0.4, cuts) is False
    assert score_meets_threshold('person', 0.65, 0.4, cuts) is True
    assert score_meets_threshold('shell', 0.30, 0.4, cuts) is True
    assert score_meets_threshold('shell', 0.29, 0.4, cuts) is False
    assert score_meets_threshold('bicycle', 0.40, 0.4, cuts) is True
