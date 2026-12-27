import pytest

import config


@pytest.mark.parametrize("setting, expected", [
    ("BOARD_LENGTH", 100.0),
    ("BOARD_WIDTH", 70.0),
    ("LINE_WIDTH", 0.5),
    ("CAR_LENGTH", 6.8),
    ("CAR_BODY_WIDTH", 3.0),
    ("WHEELBASE", 4.0),
    ("FRONT_TRACK_WIDTH", 3.0),
    ("REAR_TRACK_WIDTH", 3.2),
])
def test_sizes_equal_the_document(setting, expected):
    assert getattr(config, setting) == expected


def test_left_turning_radius_is_wider_than_right():
    for (_speed, left), (_speed, right) in zip(config.TURNING_RADII_LEFT,
                                               config.TURNING_RADII_RIGHT):
        assert left > right


def test_frame_size():
    assert (config.FRAME_WIDTH, config.FRAME_HEIGHT) == (640, 360)
