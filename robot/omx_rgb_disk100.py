#!/usr/bin/env python3
"""OMX-F color-marker detector. Camera only: NO robot/serial commands.

Run on Jetson desktop (e.g. in a terminal opened through RustDesk):
  /usr/bin/python3 omx_rgb_detect.py
  /usr/bin/python3 omx_rgb_detect.py --backend gst

Keys: 1/2/3 tune red/blue/green; r select work-area ROI; f full frame;
      s save HSV settings; q or Esc quit.
Use --table-xy for the 2026-11-18 fixed-view calibration at 640x480.
Disk100 variant: extrapolated coordinates are estimates; no motor access.
Coordinates are marker diagonal intersections; table XY is NOT robot-base XY.
Multiple objects per color are supported; contours have no persistent track ID.
"""
import argparse
import json
import os
from pathlib import Path
import time

import cv2
import numpy as np

DEFAULTS = {
    "red": [170, 10, 90, 255, 50, 255],
    "blue": [95, 135, 80, 255, 40, 255],
    "green": [35, 85, 70, 255, 40, 255],
}
COLORS = {"red": (0, 0, 255), "blue": (255, 0, 0), "green": (0, 200, 0)}
TRACKS = ["H min", "H max", "S min", "S max", "V min", "V max"]

# Same camera/arm observation pose, fixed turntable, and 30 mm sponge only.
# Table surface is 35 mm above desk; marker plane is 65 mm above desk.
# Independent validation points were NOT used to fit this homography.
CALIBRATION_UV = np.array([[457,227], [162,231], [311,365], [308,79]], np.float64)
CALIBRATION_XY = np.array([[-80,0], [80,0], [0,80], [0,-80]], np.float64)


def table_homography():
    rows, values = [], []
    for (u, v), (x, y) in zip(CALIBRATION_UV, CALIBRATION_XY):
        rows.extend([[u,v,1,0,0,0,-x*u,-x*v], [0,0,0,u,v,1,-y*u,-y*v]])
        values.extend([x, y])
    return np.append(np.linalg.solve(rows, values), 1).reshape(3,3)


def table_position(u, v, homography):
    point = homography @ np.array([u, v, 1.0])
    if not np.all(np.isfinite(point)) or abs(point[2]) < 1e-9:
        return None
    xy = point[:2] / point[2]
    return xy if np.linalg.norm(xy) <= 100.0 else None


def color_mask(hsv, bounds):
    h0, h1, s0, s1, v0, v1 = bounds
    if s0 > s1 or v0 > v1:
        return np.zeros(hsv.shape[:2], np.uint8)
    if h0 <= h1:
        mask = cv2.inRange(hsv, (h0, s0, v0), (h1, s1, v1))
    else:  # Red crosses OpenCV's hue boundary: 170..179 plus 0..10.
        mask = cv2.inRange(hsv, (h0, s0, v0), (179, s1, v1))
        mask |= cv2.inRange(hsv, (0, s0, v0), (h1, s1, v1))
    kernel = np.ones((3, 3), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)


def quad_center(contour):
    """Return actual contour quadrilateral and diagonal intersection, or None.

    A minimum-area rectangle is deliberately NOT used: perspective generally
    maps a square to a nonrectangular quadrilateral.
    """
    perimeter = cv2.arcLength(contour, True)
    if perimeter <= 0:
        return None
    for fraction in (0.01, 0.015, 0.02, 0.025, 0.03):
        polygon = cv2.approxPolyDP(contour, fraction * perimeter, True)
        if len(polygon) != 4 or not cv2.isContourConvex(polygon):
            continue
        q = polygon.reshape(4, 2).astype(np.float64)
        a, b = q[2] - q[0], q[3] - q[1]
        matrix = np.column_stack((a, -b))
        if abs(np.linalg.det(matrix)) < 1e-8:
            continue
        t, s = np.linalg.solve(matrix, q[1] - q[0])
        if not (0 < t < 1 and 0 < s < 1):
            continue
        center = q[0] + t * a
        return q, center
    return None


def detect(frame, settings, min_area, roi=None):
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    masks, objects = {}, []
    for color, bounds in settings.items():
        mask = color_mask(hsv, bounds)
        if roi is not None:
            x, y, w, h = roi
            allowed = np.zeros_like(mask)
            allowed[y:y+h, x:x+w] = 255
            mask = cv2.bitwise_and(mask, allowed)
        masks[color] = mask
        contours = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]
        for contour in contours:
            area = cv2.contourArea(contour)
            if area < min_area:
                continue
            found = quad_center(contour)
            if found is None:
                continue
            quad, center = found
            objects.append({
                "color": color,
                "u": float(center[0]),
                "v": float(center[1]),
                "center_method": "diagonal_intersection",
                "corners": quad.tolist(),
                "marker_area_px2": area,
                "bbox": cv2.boundingRect(contour),
            })
    return objects, masks


def open_camera(args):
    if args.backend == "gst":
        if not args.device.startswith("/dev/video") or not args.device[10:].isdigit():
            raise RuntimeError("Use a device such as /dev/video0.")
        pipeline = (
            f"v4l2src device={args.device} ! "
            "video/x-raw,format=YUY2,width=640,height=480,framerate=15/1 ! "
            "videoconvert ! video/x-raw,format=BGR ! "
            "appsink drop=true max-buffers=1 sync=false"
        )
        cap = cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)
    else:
        cap = cv2.VideoCapture(args.device, cv2.CAP_V4L2)
        if cap.isOpened():
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"YUYV"))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
            cap.set(cv2.CAP_PROP_FPS, 15)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            code = int(cap.get(cv2.CAP_PROP_FOURCC))
            fourcc = "".join(chr((code >> (8*i)) & 255) for i in range(4))
            print("Camera format:", repr(fourcc))
            if fourcc not in ("YUYV", "YUY2"):
                cap.release()
                raise RuntimeError("Raw YUYV was not selected. Try --backend gst.")
    if not cap.isOpened():
        cap.release()
        raise RuntimeError("Camera open failed. Close other camera viewers; check device/backend.")
    return cap


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--device", default="/dev/video0")
    p.add_argument("--backend", choices=["v4l2", "gst"], default="v4l2")
    p.add_argument("--config", type=Path, default=Path("omx_rgb_hsv.json"))
    p.add_argument("--table-xy", action="store_true",
                   help="Enable Nov17 fixed-view table XY; same observation pose, 640x480, marker plane 65mm")
    args = p.parse_args()
    if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        raise RuntimeError("Open a terminal on the Jetson desktop via RustDesk; GUI display required.")
    if not args.config.exists():
        raise RuntimeError(f'Existing tuned HSV config missing: {args.config.resolve()}')
    settings = {k: list(v) for k, v in DEFAULTS.items()}
    min_area = 100
    if args.config.exists():
        saved = json.loads(args.config.read_text())
        for color in DEFAULTS:
            values = saved["colors"][color]
            if len(values) != 6 or any(type(v) is not int or not 0 <= v <= (179 if i < 2 else 255)
                                       for i, v in enumerate(values)):
                raise ValueError(f"Invalid HSV config: {color}")
            settings[color] = values
        min_area = max(1, min(10000, int(saved.get("min_area", 100))))
        print("Loaded HSV settings:", args.config.resolve(), flush=True)
    homography = table_homography() if args.table_xy else None
    cap = open_camera(args)
    print("OMX RGB disk100 - XY within R100; EXTRAP outside reference hull", flush=True)
    if homography is not None:
        print("Table calibration: 2026-11-18; +X=taught right, +Y=taught up; marker plane=65mm.", flush=True)
        print("Use ONLY unchanged observation pose/camera/turntable. Table XY is NOT robot-base XY.", flush=True)
    print("Camera-only detector. 1/2/3: color; r: ROI; f: full frame; s: save; q: quit")
    selected, roi = "red", None
    controls = "HSV controls - 1:red 2:blue 3:green"
    try:
        cv2.namedWindow("OMX RGB", cv2.WINDOW_NORMAL)
        cv2.namedWindow(controls, cv2.WINDOW_NORMAL)
        for i, name in enumerate(TRACKS):
            cv2.createTrackbar(name, controls, settings[selected][i], 179 if i < 2 else 255, lambda _: None)
        cv2.createTrackbar("Min marker area", controls, min_area, 10000, lambda _: None)
        last_report = 0.0
        while True:
            ok, frame = cap.read()
            read_done = time.monotonic()
            if not ok or frame is None:
                raise RuntimeError("Camera frame read failed.")
            if frame.ndim != 3 or frame.shape[2] != 3:
                raise RuntimeError(f"Expected BGR frame, got {frame.shape}.")
            if homography is not None and frame.shape[:2] != (480, 640):
                raise RuntimeError("Table calibration requires the original 640x480 image; no automatic resizing.")
            settings[selected] = [cv2.getTrackbarPos(n, controls) for n in TRACKS]
            min_area = max(1, cv2.getTrackbarPos("Min marker area", controls))
            objects, masks = detect(frame, settings, min_area, roi)
            output = frame.copy()
            if homography is not None:
                hull = cv2.convexHull(CALIBRATION_UV.astype(np.int32))
                cv2.polylines(output, [hull], True, (160,160,160), 1)
                origin = np.linalg.inv(homography) @ np.array([0.0,0.0,1.0])
                origin = tuple(np.rint(origin[:2]/origin[2]).astype(int))
                cv2.drawMarker(output, origin, (0,255,255), cv2.MARKER_CROSS, 20, 2)
                cv2.putText(output, "table origin", (origin[0]+8, origin[1]-8),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0,100,100), 1)
            if roi:
                x, y, w, h = roi
                cv2.rectangle(output, (x, y), (x+w, y+h), (0, 255, 255), 1)
            for obj in objects:
                color = COLORS[obj["color"]]
                x, y, w, h = obj["bbox"]
                u, v = round(obj["u"]), round(obj["v"])
                cv2.rectangle(output, (x, y), (x+w, y+h), color, 2)
                quad = np.rint(obj["corners"]).astype(int)
                cv2.polylines(output, [quad], True, color, 2)
                cv2.line(output, tuple(quad[0]), tuple(quad[2]), color, 1)
                cv2.line(output, tuple(quad[1]), tuple(quad[3]), color, 1)
                cv2.drawMarker(output, (u, v), color, cv2.MARKER_CROSS, 16, 2)
                cv2.putText(output, f'{obj["color"]} ({u},{v})', (x, max(45, y-6)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
                if homography is not None:
                    xy = table_position(obj["u"], obj["v"], homography)
                    obj["table_calibration_id"] = "2026-11-18-fixed-view-65mm"
                    obj["inside_calibration_hull"] = cv2.pointPolygonTest(
                        cv2.convexHull(CALIBRATION_UV.astype(np.float32)),
                        (float(obj["u"]), float(obj["v"])), False) >= 0
                    obj["extrapolated"] = xy is not None and not obj["inside_calibration_hull"]
                    obj["x_table_mm"] = None if xy is None else float(xy[0])
                    obj["y_table_mm"] = None if xy is None else float(xy[1])
                    text = "outside R100 / invalid" if xy is None else f"table ({xy[0]:+.1f}, {xy[1]:+.1f}) mm"
                    if obj["extrapolated"]: text += " EXTRAP"
                    cv2.putText(output, text, (x, min(output.shape[0]-8, y+h+18)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1)
            mode = "table XY (fixed view)" if homography is not None else "pixels only"
            cv2.putText(output, f"Tuning: {selected} | objects: {len(objects)} | {mode}",
                        (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (30, 30, 30), 2)
            cv2.imshow("OMX RGB", output)
            cv2.imshow("Selected color mask", masks[selected])
            if read_done - last_report >= 1.0:
                # Host read-completion time, NOT hardware exposure timestamp.
                print(json.dumps({"host_read_done_s": read_done, "detections": objects}), flush=True)
                last_report = read_done
            key = cv2.waitKey(10) & 255
            # Some GUI backends return an unsupported/initial visibility value.
            # Do not treat that as a request to exit before the window is mapped.
            if key in (27, ord("q")):
                break
            if key in (ord("1"), ord("2"), ord("3")):
                selected = ["red", "blue", "green"][key - ord("1")]
                for name, value in zip(TRACKS, settings[selected]):
                    cv2.setTrackbarPos(name, controls, value)
            elif key == ord("r"):
                chosen = tuple(map(int, cv2.selectROI("Select work area", frame, False)))
                cv2.destroyWindow("Select work area")
                if chosen[2] > 0 and chosen[3] > 0:
                    roi = chosen
            elif key == ord("f"):
                roi = None
            elif key == ord("s"):
                args.config.write_text(json.dumps({"colors": settings, "min_area": min_area}, indent=2))
                print("Saved HSV settings:", args.config.resolve())
    finally:
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        raise SystemExit(f"ERROR: {exc}")
