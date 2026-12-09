"""MedRover laptop program: line following + stop detection + delivery.

Replaces follow_line.py and ball_detect_colors_new.py (run only this).

  Downward camera  192.168.50.217  -> line error (CTE) sent to the same ESP32 on port 5005
                                      (the ESP32 runs PID and drives the Arduino)
  Side camera      192.168.50.218  -> finds colored stop balls
  Delivery         "DELIVER:3,7" sent to 192.168.50.217 port 5006 -> forwarded to the
                   Arduino, which stops, dispenses, and replies DONE

Flow: enter stops/medicines -> teach ball colors on the side camera ->
      line-camera screen ('t' = teach tape color, SPACE = start line following) -> run.
Keys while running: q quit | m toggle masks | s skip waiting for DONE | click = print HSV
"""
import socket
import threading
import time

import cv2
import numpy as np

# ---------------------------------------------------------------------------
# Network
# ---------------------------------------------------------------------------
LINE_ESP_IP = "192.168.50.217"                       # downward camera + PID + Arduino link
LINE_STREAM_URL = f"http://{LINE_ESP_IP}/stream"
CTE_PORT = 5005                                      # line error goes here
CMD_PORT = 5006                                      # DELIVER commands go here
SIDE_STREAM_URL = "http://192.168.50.218/stream"     # side camera for stop balls

# ---------------------------------------------------------------------------
# Line following (from follow_line.py)
# ---------------------------------------------------------------------------
# Default tape range. NOTE: S starts at 0, so grey/white floor can match too.
# Press 't' on the start screen to learn the real tape color instead.
LINE_RANGES_DEFAULT = [((0, 0, 20), (70, 255, 255))]
ANGLE_WEIGHT = 0           # extra steering from line slope (0 = offset only)
MIN_LINE_AREA = 150        # px; ignore smaller blobs as noise

# ---------------------------------------------------------------------------
# Stop detection (side camera)
# ---------------------------------------------------------------------------
PROC_WIDTH = 320           # detection runs on a downscaled copy
MIN_RADIUS = 4             # processed pixels
MAX_RADIUS = 75
MIN_CIRCULARITY = 0.70
MIN_FILL_RATIO = 0.65
# Only trigger once the ball looks at least this big (processed px radius),
# i.e. the rover is close to it. 0 = trigger at any size.
TRIGGER_MIN_RADIUS = 0

NUM_SLOTS = 12             # must match NUM_SLOTS in arduinoMain.ino
CONFIRM_FRAMES = 5
WAIT_FOR_ACK = True
ACK_TIMEOUT = 30.0
ACK_WORDS = ("DONE",)

# Color teaching
TEACH_ROI = 40
TEACH_H_TOL = 12
TEACH_S_TOL = 60
TEACH_V_TOL = 80

COLOR_RANGES = {
    "red":    [((0, 70, 60), (10, 255, 255)), ((168, 70, 60), (179, 255, 255))],
    "orange": [((10, 80, 80), (22, 255, 255))],
    "yellow": [((23, 80, 80), (35, 255, 255))],
    "green":  [((40, 90, 70), (80, 255, 255))],
    "blue":   [((102, 130, 90), (125, 255, 255))],
    "purple": [((130, 60, 60), (160, 255, 255))],
    "pink":   [((161, 40, 100), (169, 255, 255))],
}
DRAW_BGR = {
    "red": (0, 0, 255), "orange": (0, 140, 255), "yellow": (0, 255, 255),
    "green": (0, 200, 0), "blue": (255, 0, 0), "purple": (200, 0, 150),
    "pink": (180, 105, 255),
}

LINE_WINDOW = "Line camera (.217)"
SIDE_WINDOW = "Stop camera (.218)"


# ---------------------------------------------------------------------------
# Camera: always hand back the newest frame
# ---------------------------------------------------------------------------
class LatestFrameReader:
    def __init__(self, url):
        self.cap = cv2.VideoCapture(url)
        try:
            self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        except Exception:
            pass
        self.lock = threading.Lock()
        self.frame = None
        self.ok = True
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def _loop(self):
        while self.running:
            ret, f = self.cap.read()
            if not ret:
                self.ok = False
                break
            with self.lock:
                self.frame = f

    def read(self):
        with self.lock:
            f, self.frame = self.frame, None
        return f

    def release(self):
        self.running = False
        self.thread.join(timeout=1.0)
        self.cap.release()


def wait_first_frame(reader, name, timeout=10):
    t0 = time.time()
    while time.time() - t0 < timeout:
        f = reader.read()
        if f is not None:
            print(f"{name}: {f.shape[1]}x{f.shape[0]}")
            return f
        time.sleep(0.02)
    print(f"No frames from {name}; check the URL / network.")
    return None


# ---------------------------------------------------------------------------
# TCP link to the ESP32 (used for both ports)
# ---------------------------------------------------------------------------
class TcpLink:
    def __init__(self, host, port, name):
        self.name = name
        self.sock = None
        self.buf = b""
        try:
            self.sock = socket.create_connection((host, port), timeout=3)
            self.sock.setblocking(False)
            print(f"Connected to {name} at {host}:{port}")
        except OSError as e:
            print(f"Could not connect to {name} at {host}:{port}: {e}")

    def send_line(self, msg):
        if self.sock is None:
            return False
        try:
            self.sock.sendall((msg + "\n").encode("ascii"))
            return True
        except (BlockingIOError, InterruptedError):
            return False                      # buffer full; drop this one
        except OSError as e:
            print(f"{self.name} send failed: {e}")
            self.close()
            return False

    def read_lines(self):
        """Complete lines received so far (never blocks). Also keeps the
        ESP32's echo traffic drained so its sends never stall."""
        if self.sock is None:
            return []
        try:
            while True:
                data = self.sock.recv(4096)
                if not data:
                    print(f"{self.name} closed the connection.")
                    self.close()
                    break
                self.buf += data
        except (BlockingIOError, InterruptedError):
            pass
        except OSError as e:
            print(f"{self.name} connection error: {e}")
            self.close()
        *lines, self.buf = self.buf.split(b"\n")
        return [l.decode(errors="ignore").strip() for l in lines if l.strip()]

    def close(self):
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None


# ---------------------------------------------------------------------------
# Stops / medicines prompts
# ---------------------------------------------------------------------------
def prompt_medicines(used_slots):
    meds = []
    while True:
        free = [s for s in range(NUM_SLOTS) if s not in used_slots]
        if not free:
            print("  All cylinder slots are assigned.")
            break
        name = input("  Medicine name (Enter when done with this stop): ").strip()
        if not name:
            if meds:
                break
            print("  A stop needs at least one medicine.")
            continue
        while True:
            raw = input(f"  Cylinder slot for {name} [free: {', '.join(map(str, free))}]: ").strip()
            if raw.isdigit() and int(raw) in free:
                slot = int(raw)
                break
            print(f"  Enter a free slot number from 0 to {NUM_SLOTS - 1}.")
        used_slots.add(slot)
        meds.append((name, slot))
        print(f"  Added {name} (slot {slot})")
    return meds


def prompt_stops():
    names = list(COLOR_RANGES)
    print("Stop colors available:", ", ".join(names))
    print(f"Cylinder slots are 0-{NUM_SLOTS - 1}. A stop can have several medicines.")
    print("Press Enter at the color prompt when you have added all stops.\n")
    stops, used_slots = [], set()
    while True:
        left = [n for n in names if n not in {s['color'] for s in stops}]
        if not left:
            print("All colors are used by stops.")
            break
        color = input(f"Stop {len(stops) + 1} color [{', '.join(left)}]: ").strip().lower()
        if not color:
            if stops:
                break
            print("Please add at least one stop.")
            continue
        if color not in COLOR_RANGES:
            print(f"Unknown color {color!r}.")
            continue
        if color not in left:
            print(f"{color} is already a stop.")
            continue
        meds = prompt_medicines(used_slots)
        stops.append({"color": color, "meds": meds})
        print(f"Stop {len(stops)}: {color} -> "
              + ", ".join(f"{n} (slot {s})" for n, s in meds) + "\n")
    return stops


# ---------------------------------------------------------------------------
# Color helpers
# ---------------------------------------------------------------------------
def to_np(ranges):
    return [(np.array(lo, dtype=np.uint8), np.array(hi, dtype=np.uint8)) for lo, hi in ranges]


def ranges_from_sample(h, s, v):
    s_lo = int(max(s - TEACH_S_TOL, 30))
    v_lo = int(max(v - TEACH_V_TOL, 30))
    h_lo, h_hi = int(h - TEACH_H_TOL), int(h + TEACH_H_TOL)
    if h_lo < 0:
        return [((0, s_lo, v_lo), (h_hi, 255, 255)),
                ((180 + h_lo, s_lo, v_lo), (179, 255, 255))]
    if h_hi > 179:
        return [((h_lo, s_lo, v_lo), (179, 255, 255)),
                ((0, s_lo, v_lo), (h_hi - 180, 255, 255))]
    return [((h_lo, s_lo, v_lo), (h_hi, 255, 255))]


def sample_color(frame):
    h, w = frame.shape[:2]
    x0, y0 = w // 2 - TEACH_ROI // 2, h // 2 - TEACH_ROI // 2
    patch = cv2.cvtColor(cv2.GaussianBlur(frame, (5, 5), 0), cv2.COLOR_BGR2HSV)
    patch = patch[y0:y0 + TEACH_ROI, x0:x0 + TEACH_ROI].reshape(-1, 3)
    h_, s_, v_ = np.median(patch, axis=0)
    return float(h_), float(s_), float(v_)


def draw_center_box(view):
    h, w = view.shape[:2]
    x0, y0 = w // 2 - TEACH_ROI // 2, h // 2 - TEACH_ROI // 2
    cv2.rectangle(view, (x0, y0), (x0 + TEACH_ROI, y0 + TEACH_ROI), (255, 255, 255), 2)


def put_msg(view, message, y=25, color=(255, 255, 255)):
    cv2.putText(view, message, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 4)
    cv2.putText(view, message, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)


def color_mask(hsv, ranges, kernel):
    mask = None
    for lo, hi in ranges:
        m = cv2.inRange(hsv, lo, hi)
        mask = m if mask is None else cv2.bitwise_or(mask, m)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    return mask


# ---------------------------------------------------------------------------
# Line following: frame -> error (positive = line is left of center)
# ---------------------------------------------------------------------------
def process_line(frame, line_ranges):
    """Returns (error or None, annotated view, mask)."""
    blurred = cv2.GaussianBlur(frame, (5, 5), 0)
    hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)
    mask = None
    for lo, hi in line_ranges:
        m = cv2.inRange(hsv, lo, hi)
        mask = m if mask is None else cv2.bitwise_or(mask, m)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))

    view = frame.copy()
    h, w = frame.shape[:2]
    cx, cy = w // 2, h // 2
    error = None

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    best = max(contours, key=cv2.contourArea) if contours else None
    if best is not None and cv2.contourArea(best) >= MIN_LINE_AREA:
        blob = np.zeros_like(mask)
        cv2.drawContours(blob, [best], -1, 255, -1)
        rows = np.where(blob.any(axis=1))[0]
        if len(rows) >= 2:
            sub = blob[rows] > 0
            first = sub.argmax(axis=1)
            last = sub.shape[1] - 1 - sub[:, ::-1].argmax(axis=1)
            xs = (first + last) / 2.0
            slope, intercept = np.polyfit(rows, xs, 1)

            x_ref = cy * slope + intercept
            offset_error = cx - x_ref
            error = offset_error + ANGLE_WEIGHT * slope

            cv2.drawContours(view, [best], -1, (0, 255, 0), 2)
            cv2.line(view, (int(intercept), 0), (int((h - 1) * slope + intercept), h - 1),
                     (255, 0, 255), 2)
            put_msg(view, f"Line FOUND  error {error:.1f}", 20, (0, 255, 0))
    if error is None:
        put_msg(view, "Line NOT FOUND", 20, (0, 0, 255))

    cv2.circle(view, (cx, cy), 5, (255, 255, 255), -1)
    cv2.line(view, (cx, 0), (cx, h), (0, 255, 255), 1)
    return error, view, mask


# ---------------------------------------------------------------------------
# Stop detection
# ---------------------------------------------------------------------------
def make_hsv(frame):
    h, w = frame.shape[:2]
    scale = w / PROC_WIDTH
    small = cv2.resize(frame, (PROC_WIDTH, max(1, int(round(h / scale)))), interpolation=cv2.INTER_AREA)
    hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
    return cv2.GaussianBlur(hsv, (3, 3), 0), scale


def best_blob(hsv, ranges, kernel):
    mask = color_mask(hsv, ranges, kernel)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best = None
    for c in contours:
        area = cv2.contourArea(c)
        if area <= 0:
            continue
        (x, y), radius = cv2.minEnclosingCircle(c)
        if not (MIN_RADIUS <= radius <= MAX_RADIUS):
            continue
        perimeter = cv2.arcLength(c, True)
        if perimeter == 0:
            continue
        circularity = 4 * np.pi * area / (perimeter ** 2)
        if circularity < MIN_CIRCULARITY:
            continue
        fill_ratio = area / (np.pi * radius ** 2)
        if fill_ratio < MIN_FILL_RATIO:
            continue
        score = circularity * fill_ratio
        if best is None or score > best[3]:
            best = (x, y, radius, score)
    return best


def detect_best(hsv, color_ranges, kernel):
    best = None
    for color, ranges in color_ranges.items():
        blob = best_blob(hsv, ranges, kernel)
        if blob and (best is None or blob[3] > best[4]):
            best = (color, *blob)
    if best is None:
        return None
    color, x, y, radius, _ = best
    return color, x, y, radius


# ---------------------------------------------------------------------------
# Delivery messages
# ---------------------------------------------------------------------------
def send_delivery(link, stop):
    slots = ",".join(str(s) for _, s in stop["meds"])
    msg = f"DELIVER:{slots}"
    print(f"Reached {stop['color']} stop -> sending '{msg}' "
          f"({', '.join(n for n, _ in stop['meds'])})")
    return link.send_line(msg)


def arduino_done(link):
    done = False
    for line in link.read_lines():
        print(f"Rover says: {line!r}")
        if any(w in line.upper() for w in ACK_WORDS):
            done = True
    return done


def on_mouse(event, mx, my, flags, state):
    """Left-click a video window to print the HSV at that pixel (for tuning)."""
    if event != cv2.EVENT_LBUTTONDOWN or state.get("hsv") is None:
        return
    hsv, scale = state["hsv"], state["scale"]
    px, py = int(mx / scale), int(my / scale)
    patch = hsv[max(py - 1, 0):py + 2, max(px - 1, 0):px + 2].reshape(-1, 3)
    if patch.size:
        h_, s_, v_ = patch.mean(axis=0).astype(int)
        print(f"{state['name']} HSV at ({mx},{my}): H={h_} S={s_} V={v_}")


# ---------------------------------------------------------------------------
# Setup screens
# ---------------------------------------------------------------------------
def teach_ball_colors(side_reader, colors):
    """SPACE = learn from center box, s = default range, q = quit. Returns dict or None."""
    color_ranges = {}
    for color in colors:
        frame = None
        while True:
            new = side_reader.read()
            if new is not None:
                frame = new
            elif not side_reader.ok and frame is None:
                return None
            if frame is None:
                cv2.waitKey(10)
                continue
            view = frame.copy()
            draw_center_box(view)
            put_msg(view, f"{color}: fill the box with the {color} ball. SPACE=learn s=default q=quit")
            cv2.imshow(SIDE_WINDOW, view)
            key = cv2.waitKey(10) & 0xFF
            if key == ord('q'):
                return None
            if key == ord(' '):
                h_, s_, v_ = sample_color(frame)
                color_ranges[color] = to_np(ranges_from_sample(h_, s_, v_))
                print(f"Learned {color}: H={h_:.0f} S={s_:.0f} V={v_:.0f}")
                break
            if key == ord('s'):
                color_ranges[color] = to_np(COLOR_RANGES[color])
                print(f"Using default range for {color}")
                break
    return color_ranges


def start_screen(line_reader, line_ranges):
    """Live line view. 't' = learn tape color from the center box,
    SPACE = start line following, q = quit. Returns (start?, line_ranges)."""
    print("Line camera: place the rover on the line. 't' = teach tape color, SPACE = start")
    frame = None
    while True:
        new = line_reader.read()
        if new is not None:
            frame = new
        elif not line_reader.ok and frame is None:
            return False, line_ranges
        if frame is None:
            cv2.waitKey(10)
            continue
        _, view, mask = process_line(frame, line_ranges)
        draw_center_box(view)
        put_msg(view, "SPACE=start line following  t=teach tape  q=quit", view.shape[0] - 10)
        cv2.imshow(LINE_WINDOW, view)
        cv2.imshow("Line mask", mask)
        key = cv2.waitKey(10) & 0xFF
        if key == ord('q'):
            return False, line_ranges
        if key == ord('t'):
            h_, s_, v_ = sample_color(frame)
            line_ranges = to_np(ranges_from_sample(h_, s_, v_))
            print(f"Learned tape: H={h_:.0f} S={s_:.0f} V={v_:.0f}")
        if key == ord(' '):
            cv2.destroyWindow("Line mask")
            return True, line_ranges


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------
def main():
    stops = prompt_stops()
    stop_by_color = {s["color"]: s for s in stops}
    colors = [s["color"] for s in stops]
    print(f"Looking for stops: {', '.join(colors)}")

    side_reader = LatestFrameReader(SIDE_STREAM_URL)
    line_reader = LatestFrameReader(LINE_STREAM_URL)
    cv2.namedWindow(SIDE_WINDOW)
    cv2.namedWindow(LINE_WINDOW)
    cv2.moveWindow(LINE_WINDOW, 0, 0)
    cv2.moveWindow(SIDE_WINDOW, 660, 0)
    kernel = np.ones((3, 3), np.uint8)

    def shutdown():
        side_reader.release()
        line_reader.release()
        cv2.destroyAllWindows()

    if wait_first_frame(side_reader, "side camera") is None or \
       wait_first_frame(line_reader, "line camera") is None:
        shutdown()
        return

    # 1) Teach stop colors on the side camera
    color_ranges = teach_ball_colors(side_reader, colors)
    if color_ranges is None:
        shutdown()
        return

    # 2) Connect to the ESP32 (both ports)
    cte_link = TcpLink(LINE_ESP_IP, CTE_PORT, "line ESP32 (PID)")
    cmd_link = TcpLink(LINE_ESP_IP, CMD_PORT, "line ESP32 (delivery)")
    if cte_link.sock is None:
        print("Cannot line follow without the PID connection.")

    # 3) Wait for SPACE to start line following
    start, line_ranges = start_screen(line_reader, to_np(LINE_RANGES_DEFAULT))
    if not start:
        cte_link.close()
        cmd_link.close()
        shutdown()
        return
    print("Line following started. Keys: q quit | m masks | s skip waiting | click = HSV")

    side_state = {"hsv": None, "scale": 1.0, "name": "side"}
    line_state = {"hsv": None, "scale": 1.0, "name": "line"}
    cv2.setMouseCallback(SIDE_WINDOW, on_mouse, side_state)
    cv2.setMouseCallback(LINE_WINDOW, on_mouse, line_state)

    delivered = []
    candidate, candidate_frames = None, 0
    delivering, busy_until = False, 0.0
    show_mask = False
    finished = False
    key = 255

    while not finished:
        if not line_reader.ok or not side_reader.ok:
            print("A camera stream stopped.")
            break

        # --- Delivery in progress: wait for DONE (or timeout / 's') ---
        if delivering:
            if arduino_done(cmd_link):
                print("Arduino confirmed the delivery; continuing.")
                delivering = False
            elif time.time() >= busy_until:
                print(f"No DONE within {ACK_TIMEOUT:.0f}s; continuing anyway.")
                delivering = False
            elif key == ord('s'):
                print("Skipped waiting for the Arduino; continuing.")
                delivering = False
            if not delivering and not color_ranges:
                print("All stops delivered.")
                finished = True
        else:
            arduino_done(cmd_link)          # print anything the rover says

        # --- Line camera: compute error and send it (paused while dispensing) ---
        lf = line_reader.read()
        if lf is not None:
            error, view, line_mask = process_line(lf, line_ranges)
            line_state["hsv"] = cv2.cvtColor(lf, cv2.COLOR_BGR2HSV)
            if error is not None and not delivering and not finished:
                cte_link.send_line(f"{error:.1f}")
            if delivering:
                put_msg(view, "PAUSED - dispensing", 45, (0, 0, 255))
            cv2.imshow(LINE_WINDOW, view)
            if show_mask:
                cv2.imshow("Line mask", line_mask)
        cte_link.read_lines()               # drain the ESP32's echo

        # --- Side camera: look for the next stop ---
        sf = side_reader.read()
        if sf is not None:
            hsv, scale = make_hsv(sf)
            side_state["hsv"], side_state["scale"] = hsv, scale
            found = None
            if not delivering and color_ranges and not finished:
                found = detect_best(hsv, color_ranges, kernel)
                close_enough = found is not None and found[3] >= TRIGGER_MIN_RADIUS
                if close_enough:
                    seen = found[0]
                    if seen == candidate:
                        candidate_frames += 1
                    else:
                        candidate, candidate_frames = seen, 1
                    if candidate_frames >= CONFIRM_FRAMES:
                        sent = send_delivery(cmd_link, stop_by_color[seen])
                        delivered.append(seen)
                        del color_ranges[seen]
                        candidate, candidate_frames = None, 0
                        if sent and WAIT_FOR_ACK:
                            delivering = True
                            busy_until = time.time() + ACK_TIMEOUT
                        elif not color_ranges:
                            print("All stops delivered.")
                            finished = True
                else:
                    candidate, candidate_frames = None, 0

            if found:
                color, xs, ys, rs = found
                x, y, r = xs * scale, ys * scale, rs * scale
                bgr = DRAW_BGR.get(color, (0, 255, 0))
                cv2.circle(sf, (int(x), int(y)), int(r), bgr, 2)
                slots = ",".join(str(s) for _, s in stop_by_color[color]["meds"])
                cv2.putText(sf, f"{color} stop (slots {slots}) r={rs:.0f}",
                            (int(x - r), int(y - r - 10)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, bgr, 2)
            if delivering:
                put_msg(sf, f"Delivering... waiting for DONE "
                            f"({max(0, busy_until - time.time()):.0f}s, 's' to skip)", 25, (0, 0, 255))
            else:
                put_msg(sf, "Next stops: " + (", ".join(color_ranges) or "none"), 25)
            cv2.imshow(SIDE_WINDOW, sf)
            if show_mask:
                combined = np.zeros(hsv.shape[:2], dtype=np.uint8)
                for ranges in color_ranges.values():
                    combined = cv2.bitwise_or(combined, color_mask(hsv, ranges, kernel))
                cv2.imshow("Stop mask", combined)

        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break
        if key == ord('m'):
            show_mask = not show_mask
            if not show_mask:
                for w in ("Line mask", "Stop mask"):
                    try:
                        cv2.destroyWindow(w)
                    except cv2.error:
                        pass

    # Stop the rover and clean up (closing the PID link also makes the ESP32 send STOP)
    cte_link.send_line("STOP")
    cte_link.close()
    cmd_link.close()
    shutdown()

    skipped = [c for c in colors if c not in delivered]
    print("Delivered:", ", ".join(delivered) if delivered else "none")
    if skipped:
        print("Not reached:", ", ".join(skipped))


if __name__ == "__main__":
    main()
