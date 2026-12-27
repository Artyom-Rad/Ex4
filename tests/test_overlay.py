import cv2
import numpy as np
import pytest

import config
import overlay as overlay_module
from camera_model import CameraModel
from commands import Command
from detection import Detection, LanePoint
from overlay import Overlay

GRAY = 128


def pixel_of(point):
    pixels = CameraModel().pixels_of_ground(point, config.FRAME_WIDTH, config.FRAME_HEIGHT)
    column, row = np.round(pixels[0]).astype(int)
    return row, column


def color_at(picture, point):
    return tuple(int(value) for value in picture[pixel_of(point)])


def seen_detection(red=True):
    yellow_line = np.array([(5.4, 0.0), (11.0, 0.0), (16.0, 0.0), (32.0, 0.0)])
    lane = [LanePoint(np.array([forward, 4.0]), np.array([forward, -6.0]), None)
            for forward in (12.0, 20.0)]
    return Detection([object()], yellow_line, yellow_line[0], yellow_line[1], yellow_line[2],
                     yellow_line[3] if red else None, lane, None)


def lost_detection():
    return Detection([], np.empty((0, 2)), None, None, None, None, [], None)


@pytest.fixture
def frame():
    return np.full((config.FRAME_HEIGHT, config.FRAME_WIDTH, 3), GRAY, np.uint8)


@pytest.fixture
def written(monkeypatch):
    """The texts that the overlay writes on the picture."""
    texts = []
    real_put_text = cv2.putText

    def recording_put_text(picture, text, *arguments):
        texts.append(text)
        return real_put_text(picture, text, *arguments)

    monkeypatch.setattr(overlay_module.cv2, "putText", recording_put_text)
    return texts


def test_the_given_picture_is_not_changed(frame):
    original = frame.copy()
    picture = Overlay().draw(frame, seen_detection(), Command(60, 30))
    assert np.array_equal(frame, original)
    assert picture.shape == frame.shape
    assert not np.array_equal(picture, frame)


def test_command_is_written_when_given(frame, written):
    Overlay().draw(frame, seen_detection(), Command(62.4, 30))
    assert written == ["Steering 62   Speed 30"]


def test_nothing_is_written_without_a_command(frame, written):
    Overlay().draw(frame, seen_detection())
    assert written == []


def test_lost_line_is_reported_and_has_no_dots(frame, written):
    picture = Overlay().draw(frame, lost_detection())
    assert written == ["Dashed line lost"]
    assert color_at(picture, (11.0, 0.0)) == (GRAY, GRAY, GRAY)


@pytest.mark.parametrize("point, color", [
    ((11.0, 0.0), overlay_module.ORANGE),
    ((16.0, 0.0), overlay_module.BLUE),
    ((32.0, 0.0), overlay_module.RED),
    ((13.5, 0.0), overlay_module.YELLOW),
    ((16.0, 4.0), overlay_module.LANE_CENTER_COLOR),
    ((12.0, -6.0), overlay_module.BORDER_COLOR),
])
def test_colors_appear_at_their_places(frame, point, color):
    picture = Overlay().draw(frame, seen_detection())
    assert color_at(picture, point) == color


def test_green_dot_is_at_the_nearest_visible_point_of_the_line(frame):
    """The start of the line is below the picture, so the dot moves up to the edge."""
    picture = Overlay().draw(frame, seen_detection())
    rows, columns = np.nonzero((picture == overlay_module.GREEN).all(axis=2))
    assert len(rows) > 30
    assert np.median(columns) == pytest.approx(config.FRAME_WIDTH / 2, abs=3)
    assert rows.max() < config.FRAME_HEIGHT
    assert np.median(rows) > pixel_of((11.0, 0.0))[0] + 10


def test_no_red_dot_without_a_far_point(frame):
    picture = Overlay().draw(frame, seen_detection(red=False))
    assert not (picture == overlay_module.RED).all(axis=2).any()


@pytest.mark.parametrize("right", [-10.0, 0.0, 10.0])
def test_limit_line_is_drawn(frame, right):
    picture = Overlay().draw(frame, lost_detection())
    row, column = pixel_of((config.LOOK_AHEAD_LIMIT, right))
    area = picture[row - 1:row + 2, column - 1:column + 2].reshape(-1, 3).astype(int)
    # The thin line is smoothed, so its pixels are only close to the color.
    assert np.abs(area - overlay_module.LIMIT_COLOR).max(axis=1).min() < 60


def test_small_picture_keeps_its_size():
    small = np.full((180, 320, 3), GRAY, np.uint8)
    assert Overlay().draw(small, seen_detection(), Command(50, 0)).shape == small.shape
