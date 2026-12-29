import json
import math
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

import config
from camera_model import CameraModel
from detection import CAR_FRONT, Dash, LineDetector, _ends_of_border, _without_border_pieces
from car_model import CarState
from simulator import SimulatedCamera
from track import TRACKS_FOLDER, Track, load_track

# Boards 2, 4 and 5 are pink, the others are white.
BOARDS = ["1", "2", "4", "5", "printed", "white"]
POSE_COUNT = 60
POSE_SEED = 7
SIDE_OFFSET = 1.5
TURN_OFFSET = 10.0
# A border is found at its near edge: half a line and two pixels of the ground view.
BORDER_TOLERANCE = config.LINE_WIDTH / 2 + 2 / config.GROUND_PIXELS_PER_CM
PICTURE_MARGIN = 25  # pixels, a dash this far inside is well inside the picture
VIDEOS_FOLDER = Path(__file__).resolve().parent.parent / "videos"


# One board of each color is enough here, and keeps the suite fast.
ON_BOTH_COLORS = pytest.mark.parametrize("drive", ["1", "2"], indirect=True)


@pytest.fixture(scope="module")
def detector():
    return LineDetector()


def distance_to_line(point, line):
    """Shortest distance from a point to a closed line."""
    segments = np.roll(line, -1, axis=0) - line
    squared = np.maximum((segments ** 2).sum(axis=1), 1e-12)
    along = np.clip(((point - line) * segments).sum(axis=1) / squared, 0, 1)
    return np.linalg.norm(line + segments * along[:, None] - point, axis=1).min()


def to_car(state, points):
    """Board points as (forward, right) of the car."""
    offsets = np.asarray(points) - (state.position_x, state.position_y)
    cosine, sine = math.cos(state.heading), math.sin(state.heading)
    return offsets @ np.array([[cosine, -sine], [sine, cosine]])


def pose_on_track(track, distance, side=0.0, turn=0.0):
    """A car beside the dashed line. Positive side and turn are to the right."""
    heading = track.heading_at(distance)
    position_x, position_y = track.points_at([distance])[0]
    return CarState(position_x - side * math.sin(heading), position_y + side * math.cos(heading),
                    heading + math.radians(turn))


def sees_whole_dash(track, state, car_distance):
    """True if a dash up to 17 cm ahead of the rear axle is well inside the picture."""
    for start, end in track.dashes:
        if (start - car_distance) % track.lap_length > 25:
            continue
        points = to_car(state, track.points_at(np.linspace(start, end, 10)))
        if points[:, 0].max() > 17 or points[:, 0].min() < config.GROUND_VIEW_NEAR:
            continue
        pixels = CameraModel().pixels_of_ground(points, config.FRAME_WIDTH, config.FRAME_HEIGHT)
        limit = np.array([config.FRAME_WIDTH, config.FRAME_HEIGHT]) - PICTURE_MARGIN
        if (pixels >= PICTURE_MARGIN).all() and (pixels <= limit).all():
            return True
    return False


@pytest.fixture(scope="module", params=BOARDS)
def drive(request):
    """Simulated frames at poses spread over one lap of a board."""
    track = load_track(request.param)
    camera = SimulatedCamera(track)
    random = np.random.default_rng(POSE_SEED)
    poses = []
    for distance in np.linspace(0, track.lap_length, POSE_COUNT, endpoint=False):
        state = pose_on_track(track, distance, random.uniform(-SIDE_OFFSET, SIDE_OFFSET),
                              random.uniform(-TURN_OFFSET, TURN_OFFSET))
        poses.append(SimpleNamespace(
            distance=round(float(distance), 1), state=state, image=camera.render(state),
            is_eligible=sees_whole_dash(track, state, distance)))
    return SimpleNamespace(track=track, poses=poses)


@pytest.fixture(scope="module")
def results(drive, detector):
    return [(pose, detector.detect(pose.image)) for pose in drive.poses]


def eligible(results):
    chosen = [(pose, detection) for pose, detection in results if pose.is_eligible]
    assert len(chosen) >= POSE_COUNT / 3
    return chosen


def line_errors(track, pose, detection):
    """Distance from the true dashed line of each yellow point after the first."""
    points = pose.state.to_board(detection.yellow_line[1:])
    return [distance_to_line(point, track.center) for point in points]


# --- FR-009: finding the lines ------------------------------------------------

def test_dashed_line_is_found_whenever_a_whole_dash_is_visible(results):
    missed = [pose.distance for pose, detection in eligible(results)
              if not detection.sees_dashed_line]
    assert missed == [], f"missed at distances {missed}"


def test_yellow_line_lies_on_the_dashed_line(drive, results):
    wrong = {pose.distance: round(float(max(line_errors(drive.track, pose, detection))), 2)
             for pose, detection in eligible(results)
             if detection.sees_dashed_line
             and max(line_errors(drive.track, pose, detection)) > 1.5}
    assert wrong == {}, f"distance along lap: worst error in cm {wrong}"


@pytest.mark.parametrize("side, border_name", [
    ("left_border", "outer_border"), ("right_border", "inner_border"),
])
def test_border_points_lie_on_the_matching_border(drive, results, side, border_name):
    """Driving clockwise, the outer border is on the left.

    Only frames with a dash count here: a border that crosses straight ahead has
    no known side in a single frame without the dashed line.
    """
    errors, wrong = [], []
    for pose, detection in results:
        if not detection.sees_dashed_line:
            continue
        points = [getattr(place, side) for place in detection.lane
                  if getattr(place, side) is not None]
        for point in pose.state.to_board(points) if points else []:
            error = distance_to_line(point, getattr(drive.track, border_name))
            errors.append(error)
            if error > BORDER_TOLERANCE:
                wrong.append((pose.distance, round(float(error), 2)))
    assert len(errors) >= 20
    assert wrong == [], f"{len(wrong)} of {len(errors)} points are off: {wrong}"


def test_without_dashes_every_border_point_lies_on_some_border(drive, results):
    borders = (drive.track.outer_border, drive.track.inner_border)
    for pose, detection in results:
        if not detection.sees_dashed_line:
            points = [point for place in detection.lane
                      for point in (place.left_border, place.right_border) if point is not None]
            for point in pose.state.to_board(points) if points else []:
                assert min(distance_to_line(point, border) for border in borders) <= BORDER_TOLERANCE


def picture_of_lines(borders=(), dashes=()):
    """What a car at (20, 35), facing along x, sees on a white board with these lines."""
    scale = config.BOARD_PIXELS_PER_CM
    board = np.full((int(config.BOARD_WIDTH * scale), int(config.BOARD_LENGTH * scale), 3),
                    config.BOARD_COLORS["white"], np.uint8)
    for start, end in (*borders, *dashes):
        ends = [tuple(int(value * scale) for value in point) for point in (start, end)]
        cv2.line(board, *ends, config.LINE_COLOR, int(config.LINE_WIDTH * scale))
    camera = SimulatedCamera(SimpleNamespace(
        draw=lambda: board, length=config.BOARD_LENGTH, width=config.BOARD_WIDTH))
    return camera.render(CarState(20.0, 35.0, 0.0))


def test_border_straight_across_the_path_is_reported(detector):
    detection = detector.detect(picture_of_lines(borders=[((36, 15), (36, 55))]))
    assert not detection.sees_dashed_line
    assert detection.sees_borders
    assert detection.border_ahead == pytest.approx([16.0, 0.0], abs=0.6)


def test_dashes_behind_a_border_are_not_our_line(detector):
    dashes = [((start, 42), (start + 2, 42)) for start in range(33, 50, 4)]
    border = ((24, 38.5), (60, 38.5))
    assert detector.detect(picture_of_lines(dashes=dashes)).sees_dashed_line
    assert not detector.detect(picture_of_lines([border], dashes)).sees_dashed_line


@pytest.mark.parametrize("color", ["white", "pink"])
@pytest.mark.parametrize("position_x, position_y, heading", [
    (50.0, 35.0, 0.0), (20.0, 20.0, 0.8), (80.0, 50.0, 3.0), (90.0, 35.0, 0.0),
])
def test_empty_board_has_no_lines(detector, color, position_x, position_y, heading):
    size = (int(config.BOARD_WIDTH * config.BOARD_PIXELS_PER_CM),
            int(config.BOARD_LENGTH * config.BOARD_PIXELS_PER_CM), 3)
    empty_board = SimpleNamespace(
        draw=lambda: np.full(size, config.BOARD_COLORS[color], np.uint8),
        length=config.BOARD_LENGTH, width=config.BOARD_WIDTH)
    image = SimulatedCamera(empty_board).render(CarState(position_x, position_y, heading))
    detection = detector.detect(image)
    assert not detection.sees_dashed_line
    assert not detection.sees_borders
    assert detection.yellow_line.shape == (0, 2)
    assert (detection.green, detection.orange, detection.blue, detection.red) == (None,) * 4


@pytest.mark.parametrize("level", [0, 255])
def test_uniform_picture_has_no_lines(detector, level):
    detection = detector.detect(np.full((360, 640, 3), level, np.uint8))
    assert not detection.sees_dashed_line
    assert not detection.sees_borders


def test_frame_of_detection_size_is_accepted(detector):
    track = load_track("4")
    image = SimulatedCamera(track).render(pose_on_track(track, 35))
    small = cv2.resize(image, (config.DETECTION_WIDTH, config.DETECTION_HEIGHT),
                       interpolation=cv2.INTER_AREA)
    assert detector.detect(small).sees_dashed_line


def test_missing_frame_is_rejected(detector):
    with pytest.raises(AttributeError):
        detector.detect(None)


# --- FR-010: color rules ------------------------------------------------------

@pytest.mark.parametrize("setting, value", [("LINE_DARKNESS", 0.0), ("BOARD_BRIGHTNESS", 10.0)])
def test_color_rules_come_from_config(detector, monkeypatch, setting, value):
    track = load_track("4")
    image = SimulatedCamera(track).render(pose_on_track(track, 35))
    assert detector.detect(image).sees_dashed_line
    monkeypatch.setattr(config, setting, value)
    assert not detector.detect(image).sees_dashed_line


# --- FR-011: dashes of different shapes ---------------------------------------

def board_with_dashes(dashes):
    geometry = json.loads((TRACKS_FOLDER / "board_4.json").read_text(encoding="utf-8"))
    geometry["dashes"] = dashes
    return Track(geometry)


def most_curved_distance():
    """Where the heading of board 4 changes most over 5 cm."""
    track = load_track("4")
    distances = np.arange(0.0, track.lap_length, 1.0)
    turns = [abs(np.angle(np.exp(1j * (track.heading_at(distance + 5)
                                       - track.heading_at(distance)))))
             for distance in distances]
    return float(distances[int(np.argmax(turns))])


@pytest.mark.parametrize("start, length, car_distance", [
    (45.0, 1.0, 35.0),
    (44.0, 7.0, 35.0),
    (most_curved_distance(), 5.0, most_curved_distance() - 9),
], ids=["1 cm", "7 cm", "curved"])
def test_both_ends_of_a_dash_are_found(detector, start, length, car_distance):
    track = board_with_dashes([[start, start + length]])
    state = pose_on_track(track, car_distance)
    detection = detector.detect(SimulatedCamera(track).render(state))
    assert detection.sees_dashed_line
    found = state.to_board([detection.orange, detection.blue])
    errors = np.linalg.norm(found - track.points_at([start, start + length]), axis=1)
    assert errors.max() <= 0.6, f"errors of near and far end in cm: {errors.round(2)}"


# --- FR-021 to FR-025: the dots -----------------------------------------------

def test_orange_and_blue_are_the_two_ends_of_one_dash(drive, results):
    track = drive.track
    wrong = {}
    for pose, detection in eligible(results):
        if not detection.sees_dashed_line:
            continue
        orange, blue = pose.state.to_board([detection.orange, detection.blue])
        # For each true dash, the worse of the two ends. The best dash counts.
        error = min(
            max(math.dist(orange, true_start), math.dist(blue, true_end))
            for true_start, true_end in (track.points_at(dash) for dash in track.dashes))
        if error > 1.0:
            wrong[pose.distance] = round(error, 2)
    assert wrong == {}, f"distance along lap: error in cm {wrong}"


def test_orange_is_before_blue_along_the_driving_direction(drive, results):
    for pose, detection in eligible(results):
        if detection.sees_dashed_line:
            orange, blue = pose.state.to_board([detection.orange, detection.blue])
            ahead = drive.track.distance_of(blue) - drive.track.distance_of(orange)
            assert 0 < ahead % drive.track.lap_length < 10, pose.distance


def test_green_is_the_point_of_the_yellow_line_nearest_to_the_car(results):
    parts = np.linspace(0, 1, 100)[:, np.newaxis]
    wrong = {}
    for pose, detection in eligible(results):
        if not detection.sees_dashed_line:
            continue
        assert np.array_equal(detection.green, detection.yellow_line[0])
        line = detection.yellow_line
        samples = np.vstack([start + (end - start) * parts
                             for start, end in zip(line[:-1], line[1:])])
        nearest = np.linalg.norm(samples - CAR_FRONT, axis=1).min()
        excess = math.dist(detection.green, CAR_FRONT) - nearest
        if excess > 0.1:
            wrong[pose.distance] = round(excess, 2)
    assert wrong == {}, f"distance along lap: cm farther than the nearest point {wrong}"


def test_red_is_the_far_end_only_beyond_the_limit(results):
    for pose, detection in results:
        if not detection.sees_dashed_line:
            assert detection.red is None
        elif detection.yellow_line[-1][0] > config.LOOK_AHEAD_LIMIT:
            assert np.array_equal(detection.red, detection.yellow_line[-1]), pose.distance
        else:
            assert detection.red is None, pose.distance


@pytest.mark.parametrize("dashes, has_red", [
    ([[45.0, 49.0]], False),
    ([[45.0, 49.0], [52.0, 56.0], [59.0, 64.0], [65.0, 70.0]], True),
], ids=["near dash only", "dashes beyond the limit"])
def test_red_appears_when_the_track_is_seen_far(detector, dashes, has_red):
    track = board_with_dashes(dashes)
    state = pose_on_track(track, 35.0)
    detection = detector.detect(SimulatedCamera(track).render(state))
    assert detection.sees_dashed_line
    assert (detection.red is not None) == has_red


# --- NFR-008: other light and blur --------------------------------------------

def scaled(image, factors):
    return np.clip(image * np.array(factors), 0, 255).astype(np.uint8)


CHANGES = {
    "darker": lambda image: scaled(image, 0.5),
    "brighter": lambda image: scaled(image, 1.1),
    "gradient": lambda image: scaled(image, np.linspace(0.45, 1.2, image.shape[1])[:, None]),
    "warm": lambda image: scaled(image, (0.75, 0.95, 1.1)),
    "cool": lambda image: scaled(image, (1.1, 0.95, 0.75)),
    "blur": lambda image: cv2.GaussianBlur(image, (0, 0), 1.5),
}


@ON_BOTH_COLORS
@pytest.mark.parametrize("change", CHANGES)
def test_dashed_line_is_found_in_changed_light(drive, results, detector, change):
    missed, wrong = [], {}
    chosen = eligible(results)
    for pose, unused_detection in chosen:
        detection = detector.detect(CHANGES[change](pose.image))
        if not detection.sees_dashed_line:
            missed.append(pose.distance)
        elif max(line_errors(drive.track, pose, detection)) > 1.5:
            wrong[pose.distance] = round(float(max(line_errors(drive.track, pose, detection))), 2)
    assert not missed and not wrong, (
        f"of {len(chosen)} frames: missed {missed}, off the line (distance: cm) {wrong}")


# --- Camera mismatch ----------------------------------------------------------

@ON_BOTH_COLORS
@pytest.mark.parametrize("pitch_change, height_change", [
    (1.0, 0.0), (-1.0, 0.0), (0.0, 0.2), (0.0, -0.2),
])
def test_dashed_line_is_found_with_a_slightly_wrong_camera(results, pitch_change, height_change):
    wrong_detector = LineDetector(CameraModel(height=config.CAMERA_HEIGHT + height_change,
                                              pitch=config.CAMERA_PITCH + pitch_change))
    missed = [pose.distance for pose, detection in eligible(results)
              if not wrong_detector.detect(pose.image).sees_dashed_line]
    assert missed == [], f"missed at distances {missed}"


# --- Real video ---------------------------------------------------------------

# The two ends of the next dash, checked by eye on enlarged frames of 640 x 360.
@pytest.mark.parametrize("name, index, near_end, far_end", [
    ("17.mp4", 5, (343, 311), (342, 286)),
    ("17.mp4", 1662, (379, 326), (377, 302)),
    ("17.mp4", 2560, (293, 303), (293, 286)),
    ("7.mp4", 2, (414, 316), (410, 294)),
    ("7.mp4", 426, (408, 339), (365, 318)),
    ("7.mp4", 614, (419, 338), (421, 311)),
])
def test_next_dash_is_found_in_real_video_frames(name, index, near_end, far_end):
    path = VIDEOS_FOLDER / name
    if not path.is_file():
        pytest.skip(f"the real video {path} is missing")
    video = cv2.VideoCapture(str(path))
    video.set(cv2.CAP_PROP_POS_FRAMES, index)
    has_frame, image = video.read()
    video.release()
    assert has_frame, f"frame {index} of {name} could not be read"
    detection = LineDetector().detect(image)
    assert detection.sees_dashed_line
    assert detection.sees_borders
    found = CameraModel().pixels_of_ground(
        [detection.orange, detection.blue], config.FRAME_WIDTH, config.FRAME_HEIGHT)
    # 9 pixels, because video 7 was filmed with a smaller tilt than the measured one.
    assert np.abs(found - [near_end, far_end]).max() <= 9


# --- Border points, for the local map -----------------------------------------

def test_border_points_are_ground_points_of_the_border(detector):
    detection = detector.detect(picture_of_lines(borders=[((36, 15), (36, 55))]))
    forward, right = detection.border_points.T
    assert len(forward) > 100
    assert np.abs(forward - 16).max() <= BORDER_TOLERANCE  # the car is at 20
    assert right.min() < -10 and right.max() > 10


def test_picture_without_borders_has_no_border_points(detector):
    detection = detector.detect(picture_of_lines())
    assert detection.border_points.shape == (0, 2)


# --- Small pieces behind the end of a border ----------------------------------

# A border on the right that ends 18 cm ahead, and small pieces that go on from it.
BROKEN_BORDER = ((24, 39), (38, 39))
PIECES = [((start, 39), (start + 0.8, 39)) for start in (40, 43, 46)]


def test_small_pieces_behind_the_end_of_a_border_are_not_dashes(detector):
    detection = detector.detect(picture_of_lines([BROKEN_BORDER], PIECES))
    assert detection.sees_borders
    assert not detection.sees_dashed_line


def test_the_same_pieces_are_dashes_without_the_border(detector):
    assert detector.detect(picture_of_lines(dashes=PIECES)).sees_dashed_line


def test_dashes_in_the_lane_beside_the_end_of_a_border_stay(detector):
    dashes = [((start, 35), (start + 2, 35)) for start in (28, 34, 40)]
    detection = detector.detect(picture_of_lines([((24, 41), (38, 41))], dashes))
    assert detection.sees_borders
    assert len(detection.dashes) == len(dashes)


END = np.array([20.0, 5.0])
ONWARD = np.array([1.0, 0.0])


def piece(gap, length=1.0, angle=0.0):
    """A dash that starts gap cm from the end of a border, at an angle to its direction."""
    way = np.array([math.cos(math.radians(angle)), math.sin(math.radians(angle))])
    return Dash(END + gap * way, END + (gap + length) * way)


def is_removed(candidate):
    return _without_border_pieces([candidate], [(END, ONWARD)]) == []


@pytest.mark.parametrize("gap, length, angle", [
    (1.0, 1.0, 0.0),
    (config.BORDER_GAP_MAX - 0.01, 1.0, 0.0),
    (1.0, config.BORDER_PIECE_MAX - 0.01, 0.0),
    (1.0, 1.0, config.BORDER_PIECE_ANGLE - 1),
    (1.0, 1.0, 1 - config.BORDER_PIECE_ANGLE),
], ids=["close", "largest gap", "longest", "bent right", "bent left"])
def test_piece_that_continues_a_border_is_removed(gap, length, angle):
    assert is_removed(piece(gap, length, angle))


@pytest.mark.parametrize("gap, length, angle", [
    (config.BORDER_GAP_MAX + 0.01, 1.0, 0.0),
    (1.0, config.BORDER_PIECE_MAX + 0.01, 0.0),
    (1.0, 1.0, config.BORDER_PIECE_ANGLE + 1),
    (1.0, 1.0, -config.BORDER_PIECE_ANGLE - 1),
    (1.0, 1.0, 180.0),
], ids=["too far", "too long", "turned right", "turned left", "back over the border"])
def test_piece_that_does_not_continue_a_border_stays(gap, length, angle):
    assert not is_removed(piece(gap, length, angle))


def test_order_of_the_two_ends_of_a_piece_does_not_matter():
    assert is_removed(piece(1.0).reversed())


def test_chain_of_pieces_is_removed_in_any_order():
    # Only the first one is close enough to the border itself.
    chain = [piece(gap) for gap in (9.0, 1.0, 13.0, 5.0)]
    assert _without_border_pieces(chain, [(END, ONWARD)]) == []


def test_chain_stops_at_a_gap_that_is_too_large():
    first, second = piece(1.0), piece(2.0 + config.BORDER_GAP_MAX + 0.1)
    assert _without_border_pieces([first, second], [(END, ONWARD)]) == [second]


def test_nothing_is_removed_without_a_border():
    pieces = [piece(1.0), piece(4.0)]
    assert _without_border_pieces(pieces, []) == pieces
    assert _without_border_pieces([], [(END, ONWARD)]) == []


def test_given_lists_are_not_changed():
    candidates, ends = [piece(1.0)], [(END, ONWARD)]
    _without_border_pieces(candidates, ends)
    assert len(candidates) == 1 and len(ends) == 1


def test_far_end_of_a_border_points_onward():
    forward = np.arange(10.0, 20.1, 0.25)
    border = np.column_stack([forward, 0.5 * forward])
    far_end = np.array([20.0, 10.0])
    directions = [direction for end, direction in _ends_of_border(border)
                  if np.array_equal(end, far_end)]
    assert directions
    assert directions[0] == pytest.approx(far_end / np.linalg.norm(far_end))


def test_border_that_is_too_short_to_have_a_direction_has_no_ends():
    assert _ends_of_border(np.array([[10.0, 0.0], [10.5, 0.0]])) == []


def border_points(forward, right):
    """The points of a border that is two points wide, along the given middle."""
    return np.column_stack([np.repeat(forward, 2),
                            np.repeat(right, 2) + np.tile([0.0, 0.25], len(right))])


def dashes_at(*ends):
    return [Dash(np.array(near, float), np.array(far, float)) for near, far in ends]


def test_dashes_between_the_car_and_a_far_piece_of_border_stay():
    """The end of a border near the car is left out."""
    def on_line(forward):
        return (forward, 0.1 * (forward - 24))

    forward = np.arange(34.0, 24.0, -0.25)
    ends = _ends_of_border(border_points(forward, 0.1 * (forward - 24)))
    dashes = dashes_at(*[(on_line(near), on_line(far))
                         for near, far in ((20.5, 22), (17, 18.3), (13.5, 14.8))])
    assert _without_border_pieces(dashes, ends) == dashes


def test_the_nearest_piece_is_taken_first():
    forward = np.arange(20.0, 6.0, -0.25)
    ends = _ends_of_border(border_points(forward, np.full(len(forward), 10.0)))
    farther_first = dashes_at(((23, 10), (23.6, 10)), ((21, 10), (21.6, 10)))
    assert _without_border_pieces(farther_first, ends) == []


def test_middle_of_a_half_turn_is_no_end_of_a_border():
    angles = np.linspace(-np.pi / 2, np.pi / 2, 200)
    turn = np.column_stack([16 + 4 * np.cos(angles), 4 * np.sin(angles)])
    sides = [(forward, right) for forward in np.arange(15.9, 5.0, -0.25) for right in (-4, 4)]
    dash = dashes_at(((24.3, -0.6), (24.4, 0.6)))
    assert _without_border_pieces(dash, _ends_of_border(np.vstack([turn, sides]))) == dash


def test_border_seen_only_as_two_far_pieces_has_no_direction():
    """Between them no pixel is near enough to tell in which direction the border goes on."""
    assert _ends_of_border(np.array([(10.0, 0.0), (30.0, 0.0)])) == []
