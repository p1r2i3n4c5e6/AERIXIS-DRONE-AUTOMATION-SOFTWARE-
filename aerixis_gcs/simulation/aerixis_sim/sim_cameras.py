#!/usr/bin/env python3
"""AERIXIS simulation: every drone's camera in one separate window, gimbals synced to the tracker.

For each simulated drone (Gazebo model x500_a8_I = ROS namespace droneI):
  * shows its gimbal camera (Gazebo image topic) in a grid tile;
  * points the Gazebo gimbal where the simulated A8 tracker (a8_sim_vision) points its gimbal
    (droneI/vision/frame: gimbal yaw right-positive, pitch down-negative, degrees, relative to the
    nose; Gazebo joints use the same signs in radians), so the picture shows what the tracker "sees";
  * overlays drone name, lock state, target label, distance, gimbal angles and the tracker's
    target position in the image (a cross), so a locked person should sit under the cross;
  * runs the operator's OWN person model on every drone's frames (2026-11-02, detector_worker.py
    in its own process, GPU when there is one): magenta boxes in the tiles, and the boxes go to
    the simulated tracker (droneI/vision/detections) so it locks only people the model really
    sees (sim_vision_node detection_source). --detector off = no model (ground truth only).

  sim_cameras.py [--world rescue_arena_300] [--drones N]     (q or closing the window quits)

Needs ROS 2 (sourced) for the tracker topics and Gazebo Harmonic's Python bindings for images.
Run with the system packages first: PYTHONPATH=/usr/lib/python3/dist-packages:$PYTHONPATH.
"""
import argparse
import json
import math
import os
import signal
import threading
import time

import cv2
import numpy as np
from gz.msgs10.double_pb2 import Double
from gz.msgs10.image_pb2 import Image
from gz.transport13 import Node as GzNode

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String

TILE_W, TILE_H = 640, 360
MODEL_COLOUR = (255, 60, 255)
DEFAULT_MODEL = os.path.expanduser('~/Documents/Person detection/runs/detect/runs/train/yolo26n_640_person/weights/best.pt')
WINDOW = 'AERIXIS - simulated drone cameras'
LOCK_COLOURS = {'LOCKED': (60, 200, 80), 'COAST': (40, 170, 240), 'SEARCHING': (200, 200, 200)}


class Drone:
    def __init__(self, index):
        self.index, self.name, self.model = index, f'drone{index}', f'x500_a8_{index}'
        self.frame = None            # latest camera image (BGR)
        self.frame_t = 0.0
        self.frames = 0
        self.fps = 0.0
        self.vision = {}             # latest droneI/vision/frame 'vision' part
        self.gimbal = None           # (yaw_deg, pitch_deg) from the tracker
        self.vision_t = 0.0
        self.dets = []               # the operator's model: [[x1, y1, x2, y2, conf]] in frame pixels
        self.det_t = 0.0
        self.det_frame_t = 0.0       # frame the detections belong to
        self.det_ms = 0.0
        self.lock = threading.Lock()


class Bridge(Node):
    """ROS side: the simulated tracker's state per drone. One bridge per ROS domain (2026-12-06): each
    simulated drone has its own domain (base + index, launch/sim.sh), so the window joins every one."""
    def __init__(self, drones, context=None, suffix=''):
        super().__init__('aerixis_sim_cameras' + suffix, context=context)
        self.det_pubs = {}
        for d in drones:
            self.create_subscription(String, f'/{d.name}/vision/frame', lambda m, d=d: self.on_frame(d, m), 10)
            self.det_pubs[d.name] = self.create_publisher(String, f'/{d.name}/vision/detections', 10)

    def publish_detections(self, drone, value):
        self.det_pubs[drone.name].publish(String(data=json.dumps(value)))

    @staticmethod
    def on_frame(drone, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        vision = data.get('vision') or {}
        g = vision.get('gimbal') or {}
        with drone.lock:
            drone.vision = vision
            if 'yaw' in g and 'pitch' in g:
                drone.gimbal = (float(g['yaw']), float(g['pitch']))
            drone.vision_t = time.time()


def discover(world, timeout=60.0):
    """Drone models present in the Gazebo world (x500_a8_0, x500_a8_1, ...)."""
    node, found, start = GzNode(), set(), time.time()
    while time.time() - start < timeout:
        for topic in node.topic_list():
            prefix = f'/world/{world}/model/x500_a8_'
            if topic.startswith(prefix) and topic.endswith('/sensor/camera/image'):
                found.add(int(topic[len(prefix):].split('/')[0]))
        if found:
            time.sleep(2.0)     # let the other instances appear (spawned a few seconds apart)
            for topic in node.topic_list():
                prefix = f'/world/{world}/model/x500_a8_'
                if topic.startswith(prefix) and topic.endswith('/sensor/camera/image'):
                    found.add(int(topic[len(prefix):].split('/')[0]))
            return sorted(found)
        time.sleep(1.0)
    return []


class ModelDetector:
    """The operator's person model in its own process (detector_worker.py); one frame per drone in
    turn, each drone at most `hz` times a second."""

    def __init__(self, path, hz, publish):
        import subprocess
        env = dict(os.environ)
        env.pop('PYTHONPATH', None)          # the model needs the operator's own packages first
        # CPU budget (2026-12-06): on a laptop without CUDA the model took 7 cores for 4 feeds and slowed
        # Gazebo to 0.4x real time. Two threads; the drones' own detection does not use this window.
        for key in ('OMP_NUM_THREADS', 'MKL_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'TORCH_NUM_THREADS'):
            env.setdefault(key, os.environ.get('SIM_DETECTOR_THREADS', '2'))
        self.proc = subprocess.Popen(['/usr/bin/python3', os.path.join(os.path.dirname(os.path.abspath(__file__)), 'detector_worker.py'), path],
                                     stdin=subprocess.PIPE, stdout=subprocess.PIPE, env=env)
        self.hz, self.publish = hz, publish
        self.ready, self.info, self.error = False, {}, ''

    def start(self, drones):
        threading.Thread(target=self.loop, args=(drones,), daemon=True).start()

    def loop(self, drones):
        line = self.proc.stdout.readline()
        try:
            self.info = json.loads(line) if line else dict(ready=False, error='the model process ended')
        except ValueError:
            self.info = dict(ready=False, error=line.decode(errors='replace')[:200])
        self.ready = bool(self.info.get('ready'))
        if not self.ready:
            self.error = str(self.info.get('error', 'model not loaded'))
            print('Person model not used:', self.error, flush=True)
            return
        print(f"Person model {self.info.get('model')} on {self.info.get('device')}", flush=True)
        done = {d.name: 0.0 for d in drones}
        while True:
            busy = False
            for d in drones:
                with d.lock:
                    frame, frame_t = (None, 0.0) if d.frame is None else (d.frame, d.frame_t)
                if frame is None or frame_t <= done[d.name] or time.time() - done[d.name] < 1.0 / self.hz \
                        or time.time() - frame_t > 1.0:
                    continue
                h, w = frame.shape[:2]
                try:
                    self.proc.stdin.write((json.dumps(dict(id=d.name, w=w, h=h, t=frame_t)) + '\n').encode())
                    self.proc.stdin.write(np.ascontiguousarray(frame).tobytes()); self.proc.stdin.flush()
                    result = json.loads(self.proc.stdout.readline())
                except (OSError, ValueError):
                    self.ready, self.error = False, 'the model process stopped'
                    print('Person model stopped', flush=True)
                    return
                done[d.name] = time.time()
                with d.lock:
                    d.dets, d.det_t, d.det_frame_t, d.det_ms = result['boxes'], time.time(), frame_t, result['ms']
                self.publish(d, dict(width=w, height=h, boxes=result['boxes'], infer_ms=result['ms'],
                                     frame_age_s=round(time.time() - frame_t, 3), model=self.info.get('model')))
                busy = True
            if not busy:
                time.sleep(0.01)


DETECTOR = None


def tile(drone):
    with drone.lock:
        img = None if drone.frame is None else drone.frame.copy()
        vision, gimbal, fresh = dict(drone.vision), drone.gimbal, time.time() - drone.vision_t < 2.0
        age = time.time() - drone.frame_t
    fw, fh = (TILE_W, TILE_H) if img is None else (img.shape[1], img.shape[0])
    if img is None or age > 3.0:
        img = np.full((TILE_H, TILE_W, 3), 32, np.uint8)
        cv2.putText(img, 'waiting for camera...', (180, 185), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (180, 180, 180), 2)
    elif img.shape[:2] != (TILE_H, TILE_W):
        img = cv2.resize(img, (TILE_W, TILE_H))
    h, w = img.shape[:2]
    # The operator's model: its boxes (frame pixels; the tile may be scaled).
    with drone.lock:
        dets, det_age, det_ms = list(drone.dets), time.time() - drone.det_t, drone.det_ms
    if DETECTOR is not None and det_age < 1.0 and img is not None:
        sx, sy = w / fw, h / fh
        for x1, y1, x2, y2, conf in dets:
            p1, p2 = (int(x1 * sx), int(y1 * sy)), (int(x2 * sx), int(y2 * sy))
            cv2.rectangle(img, p1, p2, MODEL_COLOUR, 2)
            cv2.putText(img, f'person {conf:.2f}', (p1[0], max(40, p1[1] - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, MODEL_COLOUR, 1)
    if DETECTOR is not None:
        note = (f'my model: {len(dets)} person{"" if len(dets) == 1 else "s"} · {det_ms:.0f} ms' if DETECTOR.ready and det_age < 2.0
                else f'my model: {DETECTOR.error or "loading..."}' if not DETECTOR.ready else 'my model: no fresh frame')
        cv2.putText(img, note[:70], (10, h - 34), cv2.FONT_HERSHEY_SIMPLEX, 0.5, MODEL_COLOUR, 1)
    # Centre reticle (where the tracker steers the person to).
    cv2.line(img, (w // 2 - 12, h // 2), (w // 2 + 12, h // 2), (255, 255, 255), 1)
    cv2.line(img, (w // 2, h // 2 - 12), (w // 2, h // 2 + 12), (255, 255, 255), 1)
    state = vision.get('lock_state', 'no tracker') if fresh else 'no tracker'
    colour = LOCK_COLOURS.get(state, (160, 160, 160))
    if fresh and vision.get('locked'):
        x = int(w / 2 + float(vision.get('err_x', 0.0)) * w / 2)
        y = int(h / 2 + float(vision.get('err_y', 0.0)) * h / 2)
        cv2.drawMarker(img, (x, y), colour, cv2.MARKER_TILTED_CROSS, 26, 2)
        cv2.circle(img, (x, y), 18, colour, 2)
    # Top banner.
    cv2.rectangle(img, (0, 0), (w, 30), (20, 24, 34), -1)
    cv2.putText(img, drone.name, (10, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
    label = vision.get('label') if vision.get('locked') else None
    text = state + (f'  {label}' if label else '')
    if vision.get('dist_m') is not None and vision.get('locked'):
        text += f'  {float(vision["dist_m"]):.0f} m'
    cv2.putText(img, text, (110, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.55, colour, 2)
    info = f'{drone.fps:4.1f} fps'
    if gimbal:
        info = f'gimbal yaw {gimbal[0]:+.0f}  pitch {gimbal[1]:+.0f}   ' + info
    cv2.putText(img, info, (w - 330, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (200, 210, 225), 1)
    if vision.get('suppressed'):
        cv2.putText(img, 'lock suppressed by mission', (10, h - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (40, 170, 240), 1)
    return img


def grid(tiles):
    n = len(tiles)
    cols = 1 if n == 1 else 2
    rows = math.ceil(n / cols)
    blank = np.full((TILE_H, TILE_W, 3), 18, np.uint8)
    tiles = tiles + [blank] * (rows * cols - n)
    return np.vstack([np.hstack(tiles[r * cols:(r + 1) * cols]) for r in range(rows)])


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--world', default='rescue_arena_300')
    parser.add_argument('--drones', type=int, default=0, help='0 = find them in Gazebo')
    parser.add_argument('--snapshot', default='', help='write one grid image to this file and exit (tests)')
    parser.add_argument('--detector', default=os.environ.get('AERIXIS_SIM_DETECTOR', DEFAULT_MODEL),
                        help="the operator's person model (.pt / .onnx for Ultralytics); 'off' = none")
    parser.add_argument('--detect-hz', type=float, default=float(os.environ.get('SIM_DETECT_HZ', '2.0')),
                        help='model runs per drone per second (2 with 4 drones keeps Gazebo at real time on a laptop)')
    args = parser.parse_args()
    global DETECTOR

    indices = list(range(args.drones)) if args.drones else discover(args.world)
    if not indices:
        raise SystemExit(f'No simulated drone cameras found in Gazebo world {args.world}.')
    drones = [Drone(i) for i in indices]
    print(f'Camera window for {", ".join(d.name for d in drones)}', flush=True)

    gz = GzNode()
    pubs = {}
    callbacks = {}
    topic_of = lambda d: f'/world/{args.world}/model/{d.model}/link/camera_link/sensor/camera/image'
    for d in drones:
        def on_image(msg, d=d):
            img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
            now = time.time()
            with d.lock:
                d.frame = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
                if d.frame_t:
                    d.fps = 0.9 * d.fps + 0.1 / max(1e-3, now - d.frame_t)
                d.frame_t = now
                d.frames += 1
        callbacks[d.name] = on_image
        gz.subscribe(Image, topic_of(d), on_image)
        pubs[d.name] = (gz.advertise(f'/model/{d.model}/command/gimbal_yaw', Double),
                        gz.advertise(f'/model/{d.model}/command/gimbal_pitch', Double))

    # One ROS context per drone domain (SIM_DOMAIN_PER_DRONE=0: the old single shared domain).
    base = int(os.environ.get('ROS_DOMAIN_ID', '0') or 0)
    per_drone = os.environ.get('SIM_DOMAIN_PER_DRONE', '1') == '1'
    groups = {}
    for d in drones:
        groups.setdefault(base + d.index if per_drone else base, []).append(d)
    bridges = {}
    contexts = []
    for domain, members in sorted(groups.items()):
        ctx = rclpy.Context()
        rclpy.init(context=ctx, domain_id=domain)
        contexts.append(ctx)
        node = Bridge(members, context=ctx, suffix='' if len(groups) == 1 else '_%d' % domain)
        executor = SingleThreadedExecutor(context=ctx)
        executor.add_node(node)
        threading.Thread(target=executor.spin, daemon=True).start()
        for d in members:
            bridges[d.name] = node
    # Stopped by the launcher / GCS (INT or TERM): leave quietly. Set after rclpy.init(), which
    # installs its own SIGINT handler.
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: os._exit(0))

    class AnyBridge:
        """Detections go out on the drone's own domain."""
        @staticmethod
        def publish_detections(drone, value):
            bridges[drone.name].publish_detections(drone, value)
    bridge = AnyBridge()
    if args.detector and args.detector != 'off' and os.path.exists(args.detector):
        DETECTOR = ModelDetector(args.detector, args.detect_hz, bridge.publish_detections)
        DETECTOR.start(drones)
    elif args.detector != 'off':
        print(f'No person model at {args.detector}: ground truth only', flush=True)

    def sync_gimbals():
        msg = Double()
        while contexts[0].ok():
            for d in drones:
                with d.lock:
                    gimbal = d.gimbal
                yaw, pitch = gimbal if gimbal else (0.0, -45.0)   # tracker not up yet: A8 search pose
                yaw_pub, pitch_pub = pubs[d.name]
                msg.data = math.radians(max(-160.0, min(160.0, yaw))); yaw_pub.publish(msg)
                msg.data = math.radians(max(-90.0, min(25.0, pitch))); pitch_pub.publish(msg)
            time.sleep(0.05)
    threading.Thread(target=sync_gimbals, daemon=True).start()

    def resubscribe():
        """2026-11-02: after the Gazebo 3D window was reopened, drones 1-3 stayed on "waiting for
        camera..." although Gazebo published their images. A drone whose pictures stop for 5 s
        while another drone's keep coming is subscribed again."""
        while True:
            time.sleep(2.0)
            now = time.time()
            if not any(now - d.frame_t < 2.0 for d in drones):
                continue                      # nothing arrives at all: the simulation is down
            for d in drones:
                if now - d.frame_t > 5.0 and now - getattr(d, 'resub_t', 0.0) > 10.0:
                    d.resub_t = now
                    try:
                        gz.unsubscribe(topic_of(d))
                    except Exception:
                        pass
                    gz.subscribe(Image, topic_of(d), callbacks[d.name])
                    print(f'{d.name}: camera subscribed again', flush=True)
    threading.Thread(target=resubscribe, daemon=True).start()

    if args.snapshot:
        deadline = time.time() + 20
        while time.time() < deadline and not all(d.frame is not None and d.vision_t for d in drones):
            time.sleep(0.2)
        time.sleep(3.0)     # let the gimbal reach the tracker's angles
        cv2.imwrite(args.snapshot, grid([tile(d) for d in drones]))
        print('snapshot', args.snapshot, flush=True)
    else:
        cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
        cols = 1 if len(drones) == 1 else 2
        cv2.resizeWindow(WINDOW, TILE_W * cols, TILE_H * math.ceil(len(drones) / cols))
        # Closing the window: with GTK, WND_PROP_VISIBLE is always -1 (unsupported), so watch a
        # property that reads 0 while the window exists and -1 once the user has closed it.
        # Check BEFORE drawing: cv2.imshow re-creates a window the user has just closed with X, so
        # checking after it never saw the window gone (the X did nothing, 2026-10-31).
        seen_open = False
        next_world_check = time.time() + 15.0
        while True:
            if seen_open and cv2.getWindowProperty(WINDOW, cv2.WND_PROP_AUTOSIZE) < 0:
                break                                    # closed with the window's X
            # The simulation stopped (Gazebo window closed, Stop pressed): close with it.
            if time.time() > next_world_check:
                next_world_check = time.time() + 2.0
                newest = max((d.frame_t for d in drones), default=0.0)
                if time.time() - newest > 6.0 and not any(t.startswith(f'/world/{args.world}/') for t in gz.topic_list()):
                    print('Simulation ended: closing the camera window', flush=True)
                    break
            cv2.imshow(WINDOW, grid([tile(d) for d in drones]))
            key = cv2.waitKey(50) & 0xFF
            if key in (ord('q'), ord('Q'), 27):
                break
            seen_open = seen_open or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_AUTOSIZE) >= 0
        cv2.destroyAllWindows()
    # Gazebo's transport threads abort ("terminate called...") if torn down normally: exit directly.
    os._exit(0)


if __name__ == '__main__':
    main()
