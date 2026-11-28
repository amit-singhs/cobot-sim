#!/usr/bin/env python3
"""
Track the simulated arm through a normal webcam (or a video / screenshot) and,
optionally, make a second simulator instance mimic it.

Setup for the "mimic" demo
  1. Robot A (the leader) shows its viewer in camera-tracking mode, full screen:
       http://<robot-A>:8090/?scene=tracking&view=tracking&ui=0
  2. Point a webcam at that screen (or use --screen to capture the screen directly... see below).
  3. Run this script. It finds the five coloured joint markers, estimates the
     shoulder / elbow / wrist-1 angles and, with --follow, sends them to robot B
     through its MCP endpoint.

  pip install opencv-python numpy
  python3 examples/track_arm.py                       # webcam 0, show detections
  python3 examples/track_arm.py --image frame.png     # test on a screenshot
  python3 examples/track_arm.py --follow http://localhost:8091/api/cobot-sim/v1/mcp

Markers (tracking mode, green backdrop):
  red = shoulder axis, yellow = elbow axis, blue = wrist 1 axis,
  magenta = wrist 2 axis, orange = tool.
From a front view (camera perpendicular to the arm plane, base at 0°) the
shoulder, elbow and wrist-1 angles are fully observable; base rotation and the
wrist 2/3 rotations need a second camera (e.g. a top view).
"""
import argparse
import json
import math
import sys
import time
import urllib.request

try:
    import cv2
    import numpy as np
except ImportError:
    sys.exit("Install the dependencies first:  pip install opencv-python numpy")

# OpenCV HSV: H 0-179, S 0-255, V 0-255. Ranges match the viewer's marker colours.
MARKERS = {
    "shoulder": [((0, 150, 110), (6, 255, 255)), ((172, 150, 110), (179, 255, 255))],  # red wraps around 0
    "elbow":    [((22, 120, 120), (34, 255, 255))],    # yellow
    "wrist1":   [((108, 150, 90), (126, 255, 255))],   # blue
    "wrist2":   [((140, 150, 110), (160, 255, 255))],  # magenta
    "tool":     [((9, 170, 140), (19, 255, 255))],     # orange
}
DRAW = {"shoulder": (46, 38, 227), "elbow": (0, 210, 255), "wrist1": (255, 79, 31),
        "wrist2": (200, 0, 255), "tool": (0, 122, 255)}
MIN_AREA = 25


CHAIN = ["shoulder", "elbow", "wrist1", "wrist2", "tool"]


def find_markers(frame_bgr):
    """Centroid (x, y) in pixels of each marker that is visible.

    Shoulder and elbow take the largest blob of their colour; the markers further
    down the arm take the blob closest to the previous marker in the chain, so
    scene objects of a similar colour (e.g. an orange cube) are ignored.
    """
    hsv = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)
    kernel = np.ones((3, 3), np.uint8)
    found = {}
    for idx, name in enumerate(CHAIN):
        ranges = MARKERS[name]
        mask = None
        for lo, hi in ranges:
            m = cv2.inRange(hsv, np.array(lo), np.array(hi))
            mask = m if mask is None else cv2.bitwise_or(mask, m)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        n, labels, stats, cents = cv2.connectedComponentsWithStats(mask)
        if n <= 1:
            continue
        blobs = [j for j in range(1, n) if stats[j, cv2.CC_STAT_AREA] >= MIN_AREA]
        if not blobs:
            continue
        prev = found.get(CHAIN[idx - 1]) if idx >= 2 else None
        if prev is not None:
            j = min(blobs, key=lambda b: (cents[b][0] - prev[0]) ** 2 + (cents[b][1] - prev[1]) ** 2)
        else:
            j = max(blobs, key=lambda b: stats[b, cv2.CC_STAT_AREA])
        found[name] = (float(cents[j][0]), float(cents[j][1]))
    return found


def estimate_angles(m):
    """Planar joint angles (degrees, UR convention) from marker image positions.

    Image x grows to the right (= robot +X in the front view), image y grows downward (= robot -Z).
    """
    def ang(a, b):  # robot-plane vector a->b as (dx, dz)
        return b[0] - a[0], -(b[1] - a[1])

    out = {}
    if "shoulder" in m and "elbow" in m:
        dx, dz = ang(m["shoulder"], m["elbow"])
        out["shoulder"] = math.degrees(math.atan2(-dz, -dx))
    if "elbow" in m and "wrist1" in m and "shoulder" in out:
        dx, dz = ang(m["elbow"], m["wrist1"])
        q23 = math.degrees(math.atan2(-dz, -dx))
        out["elbow"] = wrap(q23 - out["shoulder"])
    if "wrist1" in m and "wrist2" in m and "elbow" in out:
        dx, dz = ang(m["wrist1"], m["wrist2"])
        q234 = math.degrees(math.atan2(dx, -dz))
        out["wrist1"] = wrap(q234 - out["shoulder"] - out["elbow"])
    return out


def wrap(a):
    while a > 180:
        a -= 360
    while a <= -180:
        a += 360
    return a


def draw(frame, m, q):
    pts = [m[k] for k in CHAIN if k in m]
    for a, b in zip(pts, pts[1:]):
        cv2.line(frame, tuple(map(int, a)), tuple(map(int, b)), (255, 255, 255), 2)
    for k, p in m.items():
        cv2.circle(frame, tuple(map(int, p)), 9, DRAW[k], -1)
        cv2.circle(frame, tuple(map(int, p)), 9, (255, 255, 255), 2)
    text = "  ".join(f"{k} {v:6.1f}" for k, v in q.items()) or "markers not found"
    cv2.rectangle(frame, (0, 0), (frame.shape[1], 34), (0, 0, 0), -1)
    cv2.putText(frame, text, (10, 23), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
    return frame


class Follower:
    """Sends the estimated pose to another cobot-sim instance via MCP (movej)."""

    def __init__(self, url, min_change=2.0, period=0.25):
        self.url, self.min_change, self.period = url, min_change, period
        self.last_sent, self.last_t, self.id = None, 0.0, 1

    def _tool(self, name, args):
        body = json.dumps({"jsonrpc": "2.0", "id": self.id, "method": "tools/call",
                           "params": {"name": name, "arguments": args}}).encode()
        self.id += 1
        req = urllib.request.Request(self.url, data=body, headers={"Content-Type": "application/json"})
        with urllib.request.urlopen(req, timeout=3) as r:
            res = json.loads(r.read())["result"]
        return json.loads(res["content"][0]["text"]) if not res.get("isError") else None

    def update(self, q):
        if not all(k in q for k in ("shoulder", "elbow", "wrist1")):
            return
        now = time.time()
        target = [0.0, q["shoulder"], q["elbow"], q["wrist1"], -90.0, 0.0]
        if now - self.last_t < self.period:
            return
        if self.last_sent and max(abs(a - b) for a, b in zip(target, self.last_sent)) < self.min_change:
            return
        status = self._tool("get_robot_status", {})
        if status and status["queued_moves"] > 1:
            return  # let the follower catch up
        self._tool("movej", {"q": [round(v, 2) for v in target], "units": "deg", "v": 2.0, "a": 6.0})
        self.last_sent, self.last_t = target, now


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--camera", type=int, default=0, help="webcam index (default 0)")
    ap.add_argument("--video", help="read frames from a video file instead of the webcam")
    ap.add_argument("--image", help="analyse a single image and exit")
    ap.add_argument("--follow", metavar="MCP_URL", help="drive another cobot-sim instance to mimic the tracked arm")
    ap.add_argument("--no-window", action="store_true", help="print results only")
    args = ap.parse_args()

    if args.image:
        frame = cv2.imread(args.image)
        if frame is None:
            sys.exit("Cannot read " + args.image)
        m = find_markers(frame)
        q = estimate_angles(m)
        print(json.dumps({"markers_px": {k: [round(v[0]), round(v[1])] for k, v in m.items()},
                          "angles_deg": {k: round(v, 1) for k, v in q.items()}}, indent=2))
        if not args.no_window:
            out = args.image.rsplit(".", 1)[0] + "-tracked.png"
            cv2.imwrite(out, draw(frame, m, q))
            print("annotated image:", out)
        return

    cap = cv2.VideoCapture(args.video if args.video else args.camera)
    if not cap.isOpened():
        sys.exit("Cannot open the camera/video.")
    follower = Follower(args.follow) if args.follow else None
    print("Tracking... press q in the window (or Ctrl+C) to stop.")
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            m = find_markers(frame)
            q = estimate_angles(m)
            if follower:
                try:
                    follower.update(q)
                except Exception as e:  # keep tracking even if the follower is unreachable
                    print("follower:", e)
            if args.no_window:
                print({k: round(v, 1) for k, v in q.items()})
            else:
                cv2.imshow("cobot-sim tracker", draw(frame, m, q))
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
    except KeyboardInterrupt:
        pass
    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
