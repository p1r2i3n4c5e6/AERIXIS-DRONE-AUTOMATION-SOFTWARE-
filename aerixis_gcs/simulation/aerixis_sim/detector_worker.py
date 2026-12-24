#!/usr/bin/env python3
"""AERIXIS simulation: the operator's own person model on the simulated drone camera frames.

Started by sim_cameras.py as a separate process (2026-11-02): the camera window runs with the
system Python packages first (Gazebo bindings), the model with the operator's own (Ultralytics,
PyTorch, CUDA). Frames arrive on stdin, detections leave on stdout:

  in : one JSON line {"id": "drone0", "w": 640, "h": 360, "t": stamp} then w*h*3 bytes (BGR)
  out: one JSON line {"id": ..., "t": ..., "boxes": [[x1, y1, x2, y2, conf], ...], "ms": inference ms}
  first line out: {"ready": true, "model": name, "device": "cuda:0"|"cpu", "classes": {...}}

Only the 'person' class is kept (a one-class model counts as person).
"""
import os
import json
import sys
import time

import numpy as np


def main():
    path = sys.argv[1]
    conf = float(sys.argv[2]) if len(sys.argv) > 2 else 0.25
    out = sys.stdout
    try:
        import torch
        torch.set_num_threads(max(1, int(os.environ.get('TORCH_NUM_THREADS', '2'))))
        from ultralytics import YOLO
        model = YOLO(path)
        device = 'cuda:0' if torch.cuda.is_available() else 'cpu'
        names = model.names if isinstance(model.names, dict) else dict(enumerate(model.names))
        person = [k for k, v in names.items() if str(v).lower() == 'person'] or ([0] if len(names) == 1 else [])
        if not person:
            raise ValueError(f'the model has no "person" class: {names}')
        warm = np.zeros((360, 640, 3), np.uint8)
        model.predict(warm, imgsz=640, conf=conf, classes=person, verbose=False, device=device)
    except Exception as exc:   # tell the camera window why, then stop
        out.write(json.dumps(dict(ready=False, error=str(exc))) + '\n'); out.flush()
        return
    out.write(json.dumps(dict(ready=True, model=path.rsplit('/', 3)[-3] + '/' + path.rsplit('/', 1)[-1] if path.count('/') > 2 else path,
                              device=device, classes={int(k): str(v) for k, v in names.items()})) + '\n')
    out.flush()
    stdin = sys.stdin.buffer
    while True:
        header = stdin.readline()
        if not header:
            return
        meta = json.loads(header)
        size = int(meta['w']) * int(meta['h']) * 3
        data = stdin.read(size)
        if len(data) < size:
            return
        img = np.frombuffer(data, np.uint8).reshape(int(meta['h']), int(meta['w']), 3)
        t0 = time.perf_counter()
        r = model.predict(img, imgsz=640, conf=conf, classes=person, verbose=False, device=device)[0]
        ms = (time.perf_counter() - t0) * 1000.0
        boxes = [[round(float(v), 1) for v in b.xyxy[0]] + [round(float(b.conf), 3)] for b in r.boxes]
        out.write(json.dumps(dict(id=meta['id'], t=meta.get('t'), boxes=boxes, ms=round(ms, 1))) + '\n')
        out.flush()


if __name__ == '__main__':
    main()
