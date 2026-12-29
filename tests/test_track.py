import json

import numpy as np
import pytest

import config
from track import TRACKS_FOLDER, available_tracks, load_track

BOARDS = ["1", "2", "4", "5", "printed", "white"]
BOARD_2_WIDTHS = [15, 12, 16.5, 11.2, 12.5, 12, 14.5, 15, 14, 11.5]
WHITE_WIDTHS = [18.5, 11.4, 17.4, 22.5, 10.9, 22.5]
WHITE_TURNS = [210, -55, 210]
BOARD_5_WIDTHS = [12, 14.7, 15, 11.5, 16, 11.6, 15.5, 11.7, 13.5, 14]
PRINTED_WIDTH = 15.6  # free between the two borders, everywhere
# Degrees of each swing of the heading in one lap: positive is a right turn.
PICTURE_TURNS = {"1": [270, -180, 270], "2": [270, -180, 270], "4": [270, -180, 270],
                 "5": [270, -180, 270], "printed": [270, -180, 270], "white": WHITE_TURNS}


@pytest.fixture(scope="module", params=BOARDS)
def track(request):
    return load_track(request.param)


def read_measured_widths(name="2"):
    """The written measurements of a board, kept in its geometry file."""
    text = (TRACKS_FOLDER / f"board_{name}.json").read_text(encoding="utf-8")
    return json.loads(text)["measured_widths"]


def distance_to_line(point, line):
    """Shortest distance from a point to a closed line."""
    ends = np.roll(line, -1, axis=0)
    segments = ends - line
    squared = np.maximum((segments ** 2).sum(axis=1), 1e-12)
    along = np.clip(((point - line) * segments).sum(axis=1) / squared, 0, 1)
    return np.linalg.norm(line + segments * along[:, None] - point, axis=1).min()


def signed_area(line):
    across, down = line.T
    return 0.5 * np.sum(across * np.roll(down, -1) - np.roll(across, -1) * down)


def heading_swings(headings, reversal):
    """Turn angles between the places where the heading changes direction."""
    corners = [headings[0]]
    extreme = headings[0]
    direction = 1
    for heading in headings[1:]:
        if (heading - extreme) * direction > 0:
            extreme = heading
        elif (extreme - heading) * direction > reversal:
            corners.append(extreme)
            extreme = heading
            direction = -direction
    corners.append(extreme)
    return np.diff(corners)


def test_available_tracks():
    assert available_tracks() == BOARDS


@pytest.mark.parametrize("name", ["3", "", "board_1"])
def test_unknown_board_is_rejected(name):
    with pytest.raises(FileNotFoundError):
        load_track(name)


@pytest.mark.parametrize("line_name", ["center", "inner_border", "outer_border"])
def test_lines_are_closed_clockwise_and_on_the_board(track, line_name):
    line = getattr(track, line_name)
    steps = np.linalg.norm(line - np.roll(line, -1, axis=0), axis=1)
    assert steps.max() < 0.5
    # The y axis points down, so a positive area is clockwise on the picture.
    assert signed_area(line) > 0
    assert line.min() >= 0
    assert line[:, 0].max() <= track.length
    assert line[:, 1].max() <= track.width


def test_turns_follow_the_picture(track):
    distances = np.arange(0.0, track.lap_length + 1.0, 1.0)
    headings = np.degrees(np.unwrap([track.heading_at(distance) for distance in distances]))
    assert headings[-1] - headings[0] == pytest.approx(360, abs=10)
    swings = heading_swings(headings, reversal=45)
    assert len(swings) == len(PICTURE_TURNS[track.name]), swings
    assert swings == pytest.approx(PICTURE_TURNS[track.name], abs=30)


def test_lap_starts_on_the_top_straight_driving_along_x(track):
    assert track.heading_at(0.0) == pytest.approx(0.0, abs=0.15)
    assert track.points_at([0.0])[0][1] < 10


def test_dashes_have_legal_length_and_order(track):
    for start, end in track.dashes:
        assert 1.0 - 0.02 <= end - start <= 7.0 + 0.02
    for previous_dash, next_dash in zip(track.dashes, track.dashes[1:]):
        assert next_dash[0] > previous_dash[1]
    assert track.dashes[0][0] >= 0
    assert track.dashes[-1][1] <= track.lap_length


def test_board_2_stored_widths_equal_the_written_ones():
    stored = [measured["width"] for measured in read_measured_widths()]
    assert stored == BOARD_2_WIDTHS


def test_board_2_widths_are_correct_geometrically():
    assert len(read_measured_widths()) == len(BOARD_2_WIDTHS)
    for measured, written in zip(read_measured_widths(), BOARD_2_WIDTHS):
        between_centers = np.linalg.norm(np.subtract(measured["outer"], measured["inner"]))
        assert between_centers - config.LINE_WIDTH == pytest.approx(written, abs=0.05)


def test_board_2_measured_points_lie_on_the_borders():
    board = load_track("2")
    for measured in read_measured_widths():
        assert distance_to_line(np.array(measured["inner"]), board.inner_border) < 0.05
        assert distance_to_line(np.array(measured["outer"]), board.outer_border) < 0.05


def test_white_board_has_the_measured_size_and_the_written_widths():
    """Traced from the picture alone, so the written widths confirm the size of 60 x 160."""
    board = load_track("white")
    assert (board.length, board.width) == (160, 60)
    measured_widths = read_measured_widths("white")
    assert [measured["width"] for measured in measured_widths] == WHITE_WIDTHS
    for measured in measured_widths:
        between_centers = np.linalg.norm(np.subtract(measured["outer"], measured["inner"]))
        assert between_centers - config.LINE_WIDTH == pytest.approx(measured["width"], abs=0.5)


def test_board_5_has_the_written_widths():
    board = load_track("5")
    measured_widths = read_measured_widths("5")
    assert [measured["width"] for measured in measured_widths] == BOARD_5_WIDTHS
    for measured in measured_widths:
        between_centers = np.linalg.norm(np.subtract(measured["outer"], measured["inner"]))
        assert between_centers - config.LINE_WIDTH == pytest.approx(measured["width"], abs=0.5)
        assert distance_to_line(np.array(measured["inner"]), board.inner_border) < 0.5
        assert distance_to_line(np.array(measured["outer"]), board.outer_border) < 0.5


def test_printed_board_has_the_same_width_everywhere():
    """The curves of the file are the middles of the lines."""
    board = load_track("printed")
    widths = np.array([distance_to_line(point, board.outer_border)
                       for point in board.inner_border]) - config.LINE_WIDTH
    assert widths.min() == pytest.approx(PRINTED_WIDTH, abs=0.2)
    assert widths.max() == pytest.approx(PRINTED_WIDTH, abs=0.2)


@pytest.mark.parametrize("name", ["1", "4"])
def test_lane_width_on_straights(name):
    board = load_track(name)
    widths = []
    for distance in np.arange(0.0, board.lap_length, 4.0):
        turn = board.heading_at(distance + 5) - board.heading_at(distance - 5)
        if abs(np.angle(np.exp(1j * turn))) < np.radians(3):
            middle = board.points_at([distance])[0]
            nearest = np.argmin(np.linalg.norm(board.inner_border - middle, axis=1))
            inner_point = board.inner_border[nearest]
            widths.append(distance_to_line(inner_point, board.outer_border) - config.LINE_WIDTH)
    assert len(widths) >= 5
    assert min(widths) >= 9.5
    assert max(widths) <= 14.5


def test_points_wrap_around_the_lap(track):
    lap = track.lap_length
    assert track.points_at([lap + 7, -3]) == pytest.approx(track.points_at([7, lap - 3]))


def test_distance_of_is_the_inverse_of_points_at(track):
    for distance in (0.0, 50.0, 150.0, track.lap_length - 2):
        position = track.points_at([distance])[0]
        assert track.distance_of(position) == pytest.approx(distance, abs=0.3)


def test_contains(track):
    assert track.contains(track.center[::20])
    assert not track.contains([(0.0, 0.0)])
    assert not track.contains([(50.0, 20.0)])  # inside the inner border
    assert not track.contains([track.center[0], (0.0, 0.0)])


def test_draw(track):
    picture = track.draw()
    assert picture.shape == (track.width * 20, track.length * 20, 3)
    assert tuple(picture[0, 0]) == config.BOARD_COLORS[track.board_color]
    for line in (track.inner_border, track.outer_border):
        column, row = np.round(line[0] * config.BOARD_PIXELS_PER_CM).astype(int)
        assert picture[row, column].max() < 80
