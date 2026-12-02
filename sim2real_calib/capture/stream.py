"""Shared access to the overhead-camera UDP stream.

One process at a time can bind UDP 5000, so only run ONE consumer of the stream
(receive.py, or a calibration/tracking tool) at once. Stop the plain receiver
before running a calibration step.
"""
import os
import threading
import time

import cv2

# UDP tuning: tolerate reordering/overrun and give ffmpeg a big fifo so bursts
# over Tailscale don't drop whole frames.
STREAM_URL = "udp://@:5000?overrun_nonfatal=1&fifo_size=50000000"


# Open the stream with FFmpeg's start-up noise muted. Joining a live H.264 stream mid-way,
# the decoder prints hundreds of "non-existing PPS 0 referenced / decode_slice_header
# error / no frame!" lines until the first keyframe arrives - harmless, but they buried
# every step's output. They are printed inside the open call (OpenCV resets FFmpeg's log
# level there, so av_log_set_level can't stop them), so native stderr is redirected to
# /dev/null for exactly that call. A failed open still shows as cap.isOpened() == False.
# SIM2REAL_FFMPEG_VERBOSE=1 keeps the messages.
def open_stream(url=STREAM_URL):
    if os.environ.get("SIM2REAL_FFMPEG_VERBOSE") == "1":
        return cv2.VideoCapture(url, cv2.CAP_FFMPEG)
    saved_stderr, null_fd = os.dup(2), os.open(os.devnull, os.O_WRONLY)
    os.dup2(null_fd, 2)
    try:
        return cv2.VideoCapture(url, cv2.CAP_FFMPEG)
    finally:
        os.dup2(saved_stderr, 2)
        os.close(saved_stderr)
        os.close(null_fd)


# A copy of a frame brightened for DISPLAY only. The camera runs at the exposure that
# tracks the stickers best (camera_exposure.py --tune: short exposure, low gain), which
# looks almost black to a person (frame mean ~9 / 255 on light_carpet, 2026-12-01). Every
# window and rendered video shows frames through this; tracking keeps the raw frames.
# Auto-levels: the frame's 1st..97th brightness percentiles are stretched to 0..255
# (at most DISPLAY_MAX_GAIN x), then a gamma lifts the shadows. A normally exposed frame
# is left as it is. SIM2REAL_DISPLAY_RAW=1 shows the raw frames.
DISPLAY_MAX_GAIN = 12.0
DISPLAY_GAMMA = 0.6
_DISPLAY_LUTS = {}


def brighten_for_display(frame):
    if frame is None or os.environ.get("SIM2REAL_DISPLAY_RAW") == "1":
        return frame
    import numpy as np
    sample = frame[::6, ::6].reshape(-1)
    if not sample.size:
        return frame
    low, high = np.percentile(sample, (1.0, 97.0))
    if high >= 200 and low <= 30:                       # already uses the full range
        return frame
    gain = min(DISPLAY_MAX_GAIN, 255.0 / max(float(high - low), 1.0))
    key = (int(low), round(gain, 1))
    lut = _DISPLAY_LUTS.get(key)
    if lut is None:
        values = np.clip((np.arange(256) - low) * gain, 0, 255) / 255.0
        lut = (255.0 * values ** DISPLAY_GAMMA).astype(np.uint8)
        if len(_DISPLAY_LUTS) > 512:
            _DISPLAY_LUTS.clear()
        _DISPLAY_LUTS[key] = lut
    return cv2.LUT(frame, lut)


# Background reader for the Pi camera's UDP/H.264 stream.
# Attributes: cap = OpenCV capture, _frame/_stamp/_n = newest frame, its arrival
# time (time.time()) and a running frame counter (lets callers wait for NEW frames).
class LatestFrame:
    """Read a capture in a background thread, keep only the newest frame.

    Reading UDP/H.264 through OpenCV otherwise queues frames internally and you
    drift seconds behind real time. Draining in a thread keeps us live.
    """

    # Open the stream and start the reader thread (only if the capture opened).
    def __init__(self, url=STREAM_URL):
        self.url = url
        self.cap = open_stream(url)
        self._lock = threading.Lock()
        self._frame = None
        self._stamp = 0.0
        self._n = 0
        self._running = self.cap.isOpened()
        if self._running:
            self._t = threading.Thread(target=self._loop, daemon=True)
            self._t.start()

    # True if OpenCV managed to open the UDP stream.
    def opened(self):
        return self.cap.isOpened()

    # Reader thread: decode frames as fast as they arrive and keep only the newest,
    # so consumers never fall behind real time.
    def _loop(self):
        while self._running:
            ok, frame = self.cap.read()
            if not ok:
                time.sleep(0.005)
                continue
            with self._lock:
                self._frame = frame
                self._stamp = time.time()
                self._n += 1

    # Newest frame as (frame, arrival_time, frame_counter); (None, 0.0, 0) before the first.
    def read(self):
        with self._lock:
            if self._frame is None:
                return None, 0.0, 0
            return self._frame, self._stamp, self._n

    # Poll every 50 ms until a frame exists or `timeout` seconds pass.
    def wait_first(self, timeout=20.0):
        """Block until the first frame arrives; return it or None on timeout."""
        start_time = time.time()
        while time.time() - start_time < timeout:
            frame, _, _ = self.read()
            if frame is not None:
                return frame
            time.sleep(0.05)
        return None

    # Stop the reader thread, then free the capture (order matters, see docstring).
    def release(self):
        """Stop the reader thread BEFORE freeing the capture: releasing while the thread is
        inside cap.read() made it touch freed FFmpeg state (segfault on exit, which also
        cost a session's unfinalised dashboard video)."""
        self._running = False
        reader_thread = getattr(self, "_t", None)
        if reader_thread is not None:
            reader_thread.join(timeout=3.0)
            if reader_thread.is_alive():            # stuck in a blocking read: leave it to process exit
                return
        self.cap.release()


# ───────────────────────────── artifact-free still frames ─────────────────────────────
# H.264 over UDP smears whole macroblocks (grey / green blocks, ghosted tape edges) when a
# packet is late or lost. Those artifacts last a frame or a few, while a calibration scene
# (grid tape, a parked rover) does not move - so the per-pixel MEDIAN of a short burst of
# frames is the scene without them. Frames that differ from that median in more than a
# small fraction of pixels are counted as damaged and left out of `frames` (the clean
# frames callers may still sample, e.g. for sticker colours).
ARTIFACT_PIXEL_DIFF = 40          # a pixel is "different" if any channel differs by more
ARTIFACT_FRACTION = 0.003         # ... and a frame is damaged above 0.3 % such pixels


# One still of a static scene: the median frame, the undamaged frames it came from,
# how many frames were damaged, and when it was taken.
class CleanCapture:
    def __init__(self, frame, frames, n_total, n_damaged, captured_at):
        self.frame, self.frames = frame, frames
        self.n_total, self.n_damaged = n_total, n_damaged
        self.captured_at = captured_at

    # True when most frames disagree with the median: something moved during the burst.
    @property
    def scene_moving(self):
        return self.n_damaged > self.n_total // 2

    # One line for logs and window captions.
    def describe(self):
        stamp = time.strftime("%H:%M:%S", time.localtime(self.captured_at))
        text = f"frame {stamp}: median of {self.n_total}, {self.n_damaged} damaged/changed frame(s) removed"
        if self.scene_moving:
            text += " - SCENE MOVING? keep everything still and press R"
        return text


# `n` frames with distinct counters from an open LatestFrame, after `settle_s` (the decoder
# reaches a clean keyframe and frames predating the request are skipped).
def distinct_frames(source, n=15, settle_s=1.0, timeout=10.0):
    time.sleep(settle_s)
    frames, last_counter, deadline = [], None, time.time() + timeout
    while len(frames) < n and time.time() < deadline:
        frame, _, counter = source.read()
        if frame is not None and counter != last_counter:
            frames.append(frame.copy())
            last_counter = counter
        time.sleep(0.005)
    return frames


# Artifact-free still (see above). source = an open LatestFrame (kept open), or None to
# open the stream for this capture only. Returns a CleanCapture, or None without frames.
def capture_clean(source=None, n=15, settle_s=1.0, timeout=10.0, url=STREAM_URL):
    import numpy as np
    own_source = source is None
    if own_source:
        source = LatestFrame(url)
    try:
        if not source.opened() or source.wait_first(20) is None:
            return None
        frames = distinct_frames(source, n, settle_s, timeout)
    finally:
        if own_source:
            source.release()
    if not frames:
        return None
    stack = np.stack(frames)
    median_frame = np.median(stack, axis=0).astype(np.uint8)
    clean_frames, n_damaged = [], 0
    for frame in frames:
        changed = np.abs(frame.astype(np.int16) - median_frame).max(axis=2) > ARTIFACT_PIXEL_DIFF
        if changed.mean() > ARTIFACT_FRACTION:
            n_damaged += 1
        else:
            clean_frames.append(frame)
    return CleanCapture(median_frame, clean_frames or [median_frame], len(frames), n_damaged, time.time())


# Just the clean still image (or None).
def clean_frame(source=None, n=15, settle_s=1.0, url=STREAM_URL):
    capture = capture_clean(source, n, settle_s, url=url)
    return capture.frame if capture is not None else None


# Caption + key hint drawn on a copy of a still shown in a click window.
def caption(image, capture, hint="R = take a new frame"):
    lines = ([capture.describe()] if capture is not None else []) + [hint]
    height = image.shape[0]
    for index, line in enumerate(reversed(lines)):
        origin = (10, height - 12 - 22 * index)
        cv2.putText(image, line, origin, cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 4, cv2.LINE_AA)
        colour = (0, 140, 255) if capture is not None and capture.scene_moving and index == len(lines) - 1 \
            else (255, 255, 255)
        cv2.putText(image, line, origin, cv2.FONT_HERSHEY_SIMPLEX, 0.55, colour, 1, cv2.LINE_AA)
    return image
