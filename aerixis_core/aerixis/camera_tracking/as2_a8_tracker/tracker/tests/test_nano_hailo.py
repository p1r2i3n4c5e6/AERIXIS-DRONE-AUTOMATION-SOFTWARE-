"""NanoTrack on the AI HAT (nano_hailo.py) without a HAT (2026-11-06).

A stand-in for NanoHailoNets runs the three split networks (template / search / post, the same cut
as the HEFs) in float with onnxruntime behind the real pipe, worker thread and tracker-side maths.
It must track like OpenCV's TrackerNano; a worker that never answers must make update() fail fast.
Run: python3 tests/test_nano_hailo.py
"""
import multiprocessing as mp
import sys
import threading
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src'))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import nano_hailo   # noqa: E402
import dual_tracking as dt   # noqa: E402
from test_nano_ncnn import walking_scene   # noqa: E402

SPLIT = ROOT / 'model' / 'nano' / 'hailo' / 'onnx'


class FloatNets:
    """NanoHailoNets with OpenCV DNN in place of HailoRT (same inputs, outputs and correlation)."""

    def __init__(self):
        import cv2
        load = lambda n: cv2.dnn.readNetFromONNX(str(SPLIT / (n + '.onnx')))
        self.t, self.s, self.p = load('nano_template'), load('nano_search'), load('nano_post')
        self.kernels = None
        self.busy_s = 0.0

    @staticmethod
    def _blob(crop):
        return np.ascontiguousarray(crop.transpose(2, 0, 1)[None], dtype=np.float32)   # RGB in

    @staticmethod
    def _run(net, feeds, outputs):
        for name, value in feeds.items():
            net.setInput(value, name)
        return net.forward(outputs)

    def template(self, crop):
        self.kernels = self._run(self.t, {'template': self._blob(crop)}, ['kernel_reg', 'kernel_cls'])

    def search(self, crop):
        sr, sc = self._run(self.s, {'search': self._blob(crop)}, ['search_reg', 'search_cls'])
        cls, raw = self._run(self.p, {'corr_reg': nano_hailo.correlate(self.kernels[0], sr),
                                      'corr_cls': nano_hailo.correlate(self.kernels[1], sc)}, ['cls', 'bbox_raw'])
        return cls[0], np.exp(raw[0])


def run(tracker, frames, box):
    tracker.init(frames[0], box)
    out = []
    for frame in frames[1:]:
        ok, b = tracker.update(frame)
        out.append((ok, tuple(int(v) for v in b), tracker.getTrackingScore()))
    return out


def served_tracker(nets):
    tracker_end, worker_end = mp.Pipe()
    stop = threading.Event()
    threading.Thread(target=nano_hailo.serve, args=(worker_end, nets, stop), daemon=True).start()
    return nano_hailo.NanoTrackHailo(nano_hailo.NanoHailoClient(tracker_end)), stop


def test_matches_opencv_tracker_nano():
    if not SPLIT.is_dir():
        print('SKIP (no split ONNX models in %s)' % SPLIT)
        return
    frames, box = walking_scene()
    reference = run(dt.opencv_nano(ROOT / 'model'), frames, box)
    tracker, stop = served_tracker(FloatNets())
    try:
        got = run(tracker, frames, box)
    finally:
        stop.set()
    for (ok_r, box_r, score_r), (ok_h, box_h, score_h) in zip(reference, got):
        assert ok_h and ok_r
        assert max(abs(a - b) for a, b in zip(box_r, box_h)) <= 1, (box_r, box_h)
        assert abs(score_r - score_h) < 1e-3, (score_r, score_h)


def test_silent_worker_fails_fast_and_marks_nothing_failed():
    tracker_end, _worker_end = mp.Pipe()          # nobody serves the other end
    tracker = nano_hailo.NanoTrackHailo(nano_hailo.NanoHailoClient(tracker_end))
    frames, box = walking_scene(3)
    t0 = time.monotonic()
    tracker.init(frames[0], box)                    # template request times out
    ok, _ = tracker.update(frames[1])
    assert not ok and time.monotonic() - t0 < 0.5
    assert not tracker.failed                       # a timeout is not a broken engine


def test_worker_error_switches_to_opencv():
    class Broken:
        busy_s = 0.0

        def template(self, crop):
            raise RuntimeError('HAT gone')

    tracker, stop = served_tracker(Broken())
    frames, box = walking_scene(2)
    tracker.init(frames[0], box)
    assert tracker.failed
    stop.set()
    nano_hailo.CLIENT = tracker.client
    try:
        engine = dt.nano_factory(ROOT / 'model')
    finally:
        nano_hailo.CLIENT = None
    assert not isinstance(engine, nano_hailo.NanoTrackHailo)


if __name__ == '__main__':
    for name, fn in list(globals().items()):
        if name.startswith('test_'):
            fn()
            print('PASS', name)
