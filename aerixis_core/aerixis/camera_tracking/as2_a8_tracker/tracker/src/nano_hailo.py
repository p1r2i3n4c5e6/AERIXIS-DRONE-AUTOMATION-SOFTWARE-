"""NanoTrack on the Hailo AI HAT (2026-11-06). Same algorithm, crops and numbers as nano_ncnn.py /
OpenCV 4.10 TrackerNano; only the networks move to the HAT.

NanoTrack's head multiplies two live feature maps (pointwise correlation), which the Hailo compiler
refuses, so the networks were cut there (hailo_convert/nanotrack/split_nanotrack.py):

  nano_template.hef  127x127 template crop -> kernel_reg, kernel_cls (1x48x8x8)   once per lock
  nano_search.hef    255x255 search crop   -> search_reg, search_cls (1x48x16x16) every frame
  nano_post.hef      corr_reg, corr_cls (1x64x16x16) -> cls (2x16x16), bbox_raw (4x16x16)

The two correlations (64x48 @ 48x256) and the final Exp run on the CPU (~0.1 ms).

One process owns the HAT (HailoRT 4.24 here has no multi-process service), so the networks run in
the detector worker process next to the detector, on one VDevice with the HailoRT scheduler
(NanoTrack gets the higher priority). The tracker process sends crops over a pipe and waits; waiting
on a pipe releases the GIL, so the gimbal thread keeps its timing (lesson of the ncnn port).

Files: <model>/nano/hailo/{nano_template,nano_search,nano_post}.hef + nano_hailo.json (HEF stream
names -> roles). Missing files, no HAT, an error or a timeout: the tracker uses OpenCV NanoTrack.
"""
import json
import threading
import time
from pathlib import Path

import numpy as np

from nano_ncnn import NanoTrackNcnn, SCORE_SIZE

NETS = ('nano_template', 'nano_search', 'nano_post')
REQUEST_TIMEOUT_S = 0.1
CLIENT = None           # NanoHailoClient set by the tracker once the detector worker offers NanoTrack


def hailo_dir(model_dir):
    return Path(model_dir) / 'nano' / 'hailo'


def available(model_dir):
    folder = hailo_dir(model_dir)
    return all((folder / (n + '.hef')).is_file() for n in NETS) and (folder / 'nano_hailo.json').is_file()


def correlate(kernel, search):
    """Pointwise correlation of NanoTrack's head: (48,8,8) kernel, (48,16,16) search -> (1,64,16,16)."""
    k = np.asarray(kernel, dtype=np.float32).reshape(48, 64).T
    s = np.asarray(search, dtype=np.float32).reshape(48, 256)
    return (k @ s).reshape(1, 64, SCORE_SIZE, SCORE_SIZE)


def _chw(array):
    """HailoRT returns NHWC; NanoTrack works in CHW."""
    return np.transpose(np.asarray(array, dtype=np.float32)[0], (2, 0, 1))


class NanoHailoNets:
    """Worker side: the three HEFs on a shared, scheduled VDevice."""

    def __init__(self, model_dir, device):
        from hailo_platform import (HEF, ConfigureParams, FormatType, HailoStreamInterface, InferVStreams,
                                    InputVStreamParams, OutputVStreamParams)
        folder = hailo_dir(model_dir)
        manifest = json.loads((folder / 'nano_hailo.json').read_text())
        self.inputs, self.outputs, self._pipes = {}, {}, {}
        for name in NETS:
            hef = HEF(str(folder / (name + '.hef')))
            group = device.configure(hef, ConfigureParams.create_from_hef(hef, interface=HailoStreamInterface.PCIe))[0]
            try:
                group.set_scheduler_priority(20)         # ahead of the detector (default 16)
            except Exception:
                pass
            fmt = FormatType.FLOAT32 if name == 'nano_post' else FormatType.UINT8
            pipe = InferVStreams(group, InputVStreamParams.make(group, format_type=fmt),
                                 OutputVStreamParams.make(group, format_type=FormatType.FLOAT32))
            pipe.__enter__()
            self._pipes[name] = (group, pipe)
            have_in = {i.name for i in hef.get_input_vstream_infos()}
            have_out = {o.name for o in hef.get_output_vstream_infos()}
            roles = manifest[name]
            if set(roles['inputs']) != have_in or set(roles['outputs']) != have_out:
                raise ValueError('%s: HEF streams %s/%s differ from nano_hailo.json' % (name, have_in, have_out))
            self.inputs[name] = {role: stream for stream, role in roles['inputs'].items()}
            self.outputs[name] = {role: stream for stream, role in roles['outputs'].items()}
        self.kernels = None
        self.busy_s = 0.0

    def _infer(self, name, feeds):
        t0 = time.monotonic()
        out = self._pipes[name][1].infer({self.inputs[name][role]: value for role, value in feeds.items()})
        self.busy_s += time.monotonic() - t0
        return {role: out[stream] for role, stream in self.outputs[name].items()}

    def template(self, crop_rgb):
        out = self._infer('nano_template', {'template': np.ascontiguousarray(crop_rgb, dtype=np.uint8)[None]})
        self.kernels = (_chw(out['kernel_reg']), _chw(out['kernel_cls']))

    def search(self, crop_rgb):
        if self.kernels is None:
            raise RuntimeError('NanoTrack template not set')
        out = self._infer('nano_search', {'search': np.ascontiguousarray(crop_rgb, dtype=np.uint8)[None]})
        corr = {'corr_reg': correlate(self.kernels[0], _chw(out['search_reg'])),
                'corr_cls': correlate(self.kernels[1], _chw(out['search_cls']))}
        post = self._infer('nano_post', {k: np.ascontiguousarray(np.transpose(v, (0, 2, 3, 1))) for k, v in corr.items()})
        cls = _chw(post['cls'])
        bbox = np.exp(np.clip(_chw(post['bbox_raw']), -20.0, 20.0))
        return cls.astype(np.float32), bbox.astype(np.float32)

    def close(self):
        for _, pipe in self._pipes.values():
            try:
                pipe.__exit__(None, None, None)
            except Exception:
                pass
        self._pipes = {}


def serve(conn, nets, stop):
    """Worker thread: answer the tracker's NanoTrack requests until the pipe closes or stop is set."""
    while not stop.is_set():
        try:
            if not conn.poll(0.5):
                continue
            request = conn.recv()
        except (EOFError, OSError):
            return
        if request is None:
            return
        kind, crop = request
        t0 = time.monotonic()
        try:
            if kind == 't':
                nets.template(crop)
                conn.send(('ok', None, (time.monotonic() - t0) * 1000.0))
            else:
                conn.send(('ok', nets.search(crop), (time.monotonic() - t0) * 1000.0))
        except Exception as exc:          # report, keep serving (the tracker falls back)
            try:
                conn.send(('error', '%s: %s' % (type(exc).__name__, exc), 0.0))
            except (EOFError, OSError):
                return


class NanoHailoClient:
    """Tracker side of the pipe. One request in flight; a reply older than the timeout is dropped."""

    def __init__(self, conn):
        self.conn = conn
        self.lock = threading.Lock()
        self.failed = ''
        self.last_ms = 0.0
        self._late = 0

    def request(self, kind, crop):
        if self.failed:
            return None
        with self.lock:
            # Drop replies that arrived after an earlier timeout.
            while self._late and self.conn.poll():
                self.conn.recv()
                self._late -= 1
            try:
                self.conn.send((kind, np.ascontiguousarray(crop[:, :, ::-1])))     # BGR -> RGB
                if not self.conn.poll(REQUEST_TIMEOUT_S):
                    self._late += 1
                    return None
                status, payload, ms = self.conn.recv()
            except (EOFError, OSError) as exc:
                self.failed = 'NanoTrack HAT link closed: %s' % exc
                return None
        if status != 'ok':
            self.failed = payload
            print('[nano_hailo] NanoTrack on the HAT failed (%s); using OpenCV NanoTrack' % payload)
            return None
        self.last_ms = ms
        return payload if kind == 's' else True


class NanoTrackHailo(NanoTrackNcnn):
    """cv2.TrackerNano interface; networks on the HAT through NanoHailoClient."""

    def __init__(self, client):     # noqa: D107 - no ncnn nets: NanoTrackNcnn's maths only
        import cv2
        self.client = client
        self.window = cv2.createHanningWindow((SCORE_SIZE, SCORE_SIZE), cv2.CV_32F)
        offsets = (np.arange(SCORE_SIZE, dtype=np.float32) - SCORE_SIZE // 2) * 16 + 255 // 2
        self.grid_x, self.grid_y = np.meshgrid(offsets, offsets)
        self.zf = None
        self.target_pos = [0.0, 0.0]
        self.target_sz = [0.0, 0.0]
        self.image_size = (0, 0)
        self.tracking_score = 0.0
        self.last_ms = 0.0

    def _set_template(self, crop):
        self.zf = True if self.client.request('t', crop) else None

    def _score_maps(self, crop):
        maps = self.client.request('s', crop)
        self.last_ms = self.client.last_ms
        return maps

    @property
    def failed(self):
        return self.client.failed
