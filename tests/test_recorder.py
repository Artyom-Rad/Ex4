import time

import numpy as np
import pytest

import config
import recorder as recorder_module
from commands import Command
from frames import Frame
from pipeline import Pipeline
from recorder import RecordedFrame, VideoRecorder, open_video_writer
from test_pipeline import FakeCar, FakeSource, detect, run
from video_tools import video_frames

DRIVE = Command(60, 30)
SIZE = (160, 90)


def gray_frame(number, level=100):
    image = np.full((SIZE[1], SIZE[0], 3), level, np.uint8)
    return Frame(number, image, number / 25, number / 25)


def test_every_frame_is_written_in_order(tmp_path):
    path = tmp_path / "original.mp4"
    recorder = VideoRecorder(path, 25.0)
    for number in range(1, 9):
        recorder.add(gray_frame(number, 25 * number))
    recorder.close()

    levels = [image.mean() for image in video_frames(path)]
    assert levels == pytest.approx([25 * number for number in range(1, 9)], abs=6)
    assert recorder.frames == [RecordedFrame(number, number / 25, number / 25)
                               for number in range(1, 9)]
    assert next(video_frames(path)).shape == (SIZE[1], SIZE[0], 3)


def test_recorder_without_frames_makes_no_file(tmp_path):
    path = tmp_path / "original.mp4"
    recorder = VideoRecorder(path, 25.0)
    recorder.close()
    assert recorder.frames == []
    assert not path.exists()


def test_video_that_cannot_be_written_is_reported_on_close(tmp_path):
    recorder = VideoRecorder(tmp_path / "missing" / "original.mp4", 25.0)
    recorder.add(gray_frame(1))
    with pytest.raises(OSError):
        recorder.close()


def test_writer_for_a_missing_folder_is_an_error(tmp_path):
    with pytest.raises(OSError):
        open_video_writer(tmp_path / "missing" / "video.mp4", 25.0, SIZE)


class SlowWriter:
    def __init__(self):
        self.written_count = 0
        self.released = False

    def write(self, image):
        time.sleep(0.1)
        self.written_count += 1

    def release(self):
        self.released = True


def test_slow_recorder_does_not_hold_up_capture_or_control(monkeypatch, tmp_path):
    """FR-030: writing takes 0.1 s for each frame, and frames come every 0.01 s."""
    writer = SlowWriter()
    monkeypatch.setattr(recorder_module, "open_video_writer", lambda *arguments: writer)
    recorder = VideoRecorder(tmp_path / "original.mp4", 25.0)
    source = FakeSource(interval=0.01, image=np.zeros((SIZE[1], SIZE[0], 3), np.uint8))
    car = FakeCar()
    pipeline = Pipeline(source, detect, lambda *arguments: DRIVE, car, recorder.add)

    run(pipeline, source, 0.8)
    written_while_driving = writer.written_count
    recorder.close()

    # A capture that waited for the writer would get about 8 frames.
    assert pipeline.captured_count >= 25
    assert len(car.sent) >= 10
    assert DRIVE in car.commands
    assert written_while_driving < pipeline.captured_count
    # Closing waits for the rest, so no frame is lost.
    assert writer.written_count == len(recorder.frames) == pipeline.captured_count
    assert writer.released


def test_pictures_do_not_pile_up_after_a_write_error(tmp_path):
    recorder = VideoRecorder(tmp_path / "missing folder" / "original.mp4", 25.0)
    for number in range(1, 30):
        recorder.add(gray_frame(number))
    with pytest.raises(OSError):
        recorder.close()
    assert recorder._waiting.empty()


def record_one(path, width, height):
    """Record one picture and give back the picture of the video."""
    image = np.full((height, width, 3), 100, np.uint8)
    recorder = VideoRecorder(path, 25.0)
    recorder.add(Frame(1, image, 0.0, 0.0))
    recorder.close()
    assert image.shape == (height, width, 3)  # vision still gets the whole frame
    return next(video_frames(path))


@pytest.mark.parametrize("size, recorded_size", [
    ((1920, 1080), (1280, 720)),
    ((2560, 1440), (1280, 720)),
    ((2000, 1000), (1280, 640)),  # another shape keeps its shape
    ((1282, 720), (1280, 719)),
    ((1280, 720), (1280, 720)),
    ((640, 360), (640, 360)),
])
def test_wide_frames_are_shrunk_and_keep_their_shape(tmp_path, size, recorded_size):
    picture = record_one(tmp_path / "original.mp4", *size)
    height, width = picture.shape[:2]
    assert width == recorded_size[0]
    # The video codec needs even sizes, so one row can be lost.
    assert abs(height - recorded_size[1]) <= 1
    assert picture.mean() == pytest.approx(100, abs=6)


def test_width_limit_of_the_recording_comes_from_the_settings(monkeypatch, tmp_path):
    monkeypatch.setattr(config, "RECORDING_WIDTH_MAX", 320)
    assert record_one(tmp_path / "original.mp4", 640, 360).shape == (180, 320, 3)
