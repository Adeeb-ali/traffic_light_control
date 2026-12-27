"""Serve a live browser view of the webcam and the LD2450 radar."""

import argparse
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import serial

from ld2450 import StreamParser
from nightcross import CROSSING, MODES, WAITING, NightCross

WIDTH, HEIGHT = 640, 480
RANGE_MM = 6000
FOV_DEG = 60
STALE_S = 0.5
MOVING = (0, 220, 0)
STILL = (150, 150, 150)
PAGE = b"""<!doctype html><title>NightCross live view</title>
<style>body{margin:0;background:#111;display:grid;place-items:center;height:100vh}
img{max-width:100%;max-height:100vh}</style><img src="/stream" alt="Live camera and radar">"""


class State:
    def __init__(self):
        self.lock = threading.Condition()
        self.targets = ()
        self.radar_time = 0.0
        self.radar_hz = 0.0
        self.jpeg = None
        self.sequence = 0


def radar_loop(state, port_name, fpga):
    while True:
        try:
            with serial.Serial(port_name, 256000, timeout=0.05) as port:
                parser = StreamParser()
                while True:
                    data = port.read(max(1, port.in_waiting))
                    if fpga and data:
                        fpga.relay(data)
                    for byte in data:
                        frame = parser.push(byte)
                        if frame:
                            now = time.monotonic()
                            with state.lock:
                                gap = now - state.radar_time
                                if gap < STALE_S:
                                    state.radar_hz += 0.1 * (1 / max(gap, 1e-3) - state.radar_hz)
                                state.targets = tuple(t for t in frame if t.valid)
                                state.radar_time = now
        except (OSError, serial.SerialException) as error:
            print(f"radar: {error}", flush=True)
            time.sleep(1)


def text(image, message, pos, color=(230, 230, 230), scale=0.5):
    cv2.putText(image, message, pos, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(image, message, pos, cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)


def draw_map(targets):
    image = np.full((HEIGHT, HEIGHT, 3), 25, np.uint8)
    origin = (HEIGHT // 2, HEIGHT - 20)
    scale = (HEIGHT - 50) / RANGE_MM
    for metres in range(1, RANGE_MM // 1000 + 1):
        radius = int(metres * 1000 * scale)
        cv2.ellipse(image, origin, (radius, radius), 0, 270 - FOV_DEG, 270 + FOV_DEG, (70, 70, 70), 1)
        text(image, f"{metres}m", (origin[0] + 4, origin[1] - radius + 14), (130, 130, 130), 0.4)
    for side in (-1, 1):
        angle = math.radians(FOV_DEG) * side
        end = (int(origin[0] + math.sin(angle) * RANGE_MM * scale),
               int(origin[1] - math.cos(angle) * RANGE_MM * scale))
        cv2.line(image, origin, end, (70, 70, 70), 1)
    for number, target in enumerate(targets, 1):
        point = (int(origin[0] + target.x_mm * scale), int(origin[1] - target.y_mm * scale))
        color = MOVING if target.speed_cms else STILL
        cv2.circle(image, point, 8, color, -1)
        distance = math.hypot(target.x_mm, target.y_mm) / 1000
        text(image, f"{number}: {distance:.2f}m {target.speed_cms}cm/s", (point[0] + 12, point[1] + 4), color, 0.45)
    return image


def draw_camera(frame, targets, focal_px):
    for number, target in enumerate(targets, 1):
        if target.y_mm <= 0:
            continue
        column = int(WIDTH / 2 + focal_px * target.x_mm / target.y_mm)
        if 0 <= column < WIDTH:
            color = MOVING if target.speed_cms else STILL
            cv2.line(frame, (column, 40), (column, HEIGHT), color, 2)
            text(frame, str(number), (column + 6, 60), color, 0.7)


def draw_signal(image, status):
    on = {"GREEN": (0, 200, 0), "YELLOW": (0, 220, 255), "ALL_RED": (0, 0, 255),
          "WALK": (0, 0, 255), "CLEAR": (0, 0, 255)}
    vehicle = {"GREEN": 2, "YELLOW": 1}.get(status.lamps, 0)
    cv2.rectangle(image, (10, 300), (62, 446), (0, 0, 0), -1)
    for i in range(3):
        lit = i == vehicle and status.lamps in on
        cv2.circle(image, (36, 326 + 47 * i), 19, on[status.lamps] if lit else (50, 50, 50), -1)
    walk = {"WALK": ("WALK", (0, 220, 0)), "CLEAR": ("HURRY", (0, 220, 255))}
    label, color = walk.get(status.lamps, ("STOP", (0, 0, 255)))
    text(image, f"People: {label}", (74, 330), color, 0.6)
    text(image, f"Mode: {MODES.get(status.mode, status.mode)}", (74, 358))
    text(image, "Request waiting" if status.pending else "No request", (74, 382))
    if status.fault:
        text(image, f"Fault code {status.fault:04b}", (74, 406), (0, 0, 255))


def camera_loop(state, device, focal_px, fpga):
    while True:
        cam = cv2.VideoCapture(device, cv2.CAP_V4L2)
        cam.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cam.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
        cam.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
        fps, last = 0.0, time.monotonic()
        while True:
            ok, frame = cam.read()
            if not ok:
                break
            now = time.monotonic()
            fps += 0.1 * (1 / max(now - last, 1e-3) - fps)
            last = now
            with state.lock:
                live = now - state.radar_time < STALE_S
                targets = state.targets if live else ()
                hz = state.radar_hz
            draw_camera(frame, targets, focal_px)
            radar = draw_map(targets)
            if fpga:
                fpga.camera_frame()
                fpga.heartbeat()
                for valid, x, y, _ in fpga.tracks():
                    if valid:
                        scale = (HEIGHT - 50) / RANGE_MM
                        cv2.circle(radar, (int(HEIGHT // 2 + x * scale), int(HEIGHT - 20 - y * scale)),
                                   14, (0, 255, 255), 2)
                draw_signal(radar, fpga.status())
            text(frame, f"Camera {fps:.0f} FPS", (10, 24))
            text(radar, f"Radar {hz:.0f} Hz  {len(targets)} targets" if live else "Radar: no data",
                 (10, 24), (230, 230, 230) if live else (0, 0, 255))
            ok, jpeg = cv2.imencode(".jpg", np.hstack([frame, radar]), [cv2.IMWRITE_JPEG_QUALITY, 75])
            if ok:
                with state.lock:
                    state.jpeg = jpeg.tobytes()
                    state.sequence += 1
                    state.lock.notify_all()
        cam.release()
        print("camera: no frame, reopening", flush=True)
        time.sleep(1)


def make_handler(state):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path == "/":
                self.send_response(200)
                self.send_header("Content-Type", "text/html")
                self.end_headers()
                self.wfile.write(PAGE)
            elif self.path == "/stream":
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.stream()
            else:
                self.send_error(404)

        def stream(self):
            seen = 0
            try:
                while True:
                    with state.lock:
                        state.lock.wait_for(lambda: state.sequence != seen)
                        seen, jpeg = state.sequence, state.jpeg
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                     + str(len(jpeg)).encode() + b"\r\n\r\n" + jpeg + b"\r\n")
            except OSError:
                pass

        def log_message(self, *args):
            pass

    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", required=True, help="address to listen on")
    parser.add_argument("--http-port", type=int, default=8080)
    parser.add_argument("--radar", default="/dev/ttyUSB0")
    parser.add_argument("--camera", type=int, default=0)
    parser.add_argument("--fpga", action="store_true", help="use the NightCross FPGA design (needs root)")
    parser.add_argument("--night", action="store_true", help="let radar alone confirm a person")
    parser.add_argument("--waiting", type=int, nargs=4, default=(-1000, 1000, 1500, 2500),
                        metavar=("XMIN", "XMAX", "YMIN", "YMAX"), help="waiting zone in mm")
    parser.add_argument("--crossing", type=int, nargs=4, default=(-1000, 1000, 500, 1499),
                        metavar=("XMIN", "XMAX", "YMIN", "YMAX"), help="crossing zone in mm")
    parser.add_argument("--focal-px", type=float, default=600, help="uncalibrated estimate")
    args = parser.parse_args()

    fpga = None
    if args.fpga:
        fpga = NightCross()
        fpga.configure(int(args.focal_px), night=args.night)
        fpga.set_zone(WAITING, *args.waiting)
        fpga.set_zone(CROSSING, *args.crossing)

    state = State()
    threading.Thread(target=radar_loop, args=(state, args.radar, fpga), daemon=True).start()
    threading.Thread(target=camera_loop, args=(state, args.camera, args.focal_px, fpga), daemon=True).start()
    server = ThreadingHTTPServer((args.host, args.http_port), make_handler(state))
    server.daemon_threads = True
    print(f"http://{args.host}:{args.http_port}", flush=True)
    server.serve_forever()


if __name__ == "__main__":
    main()
