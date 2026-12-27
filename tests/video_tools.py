"""Reading and writing small videos in tests, one frame at a time."""

import cv2


def video_frames(path):
    """The pictures of a video, so that a long one is never kept in memory."""
    video = cv2.VideoCapture(str(path))
    try:
        has_frame, image = video.read()
        while has_frame:
            yield image
            has_frame, image = video.read()
    finally:
        video.release()


def count_frames(path):
    return sum(1 for image in video_frames(path))


def write_video(path, images, frame_rate=25.0):
    writer = None
    for image in images:
        if writer is None:
            writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), frame_rate,
                                     image.shape[1::-1])
        writer.write(image)
    writer.release()
