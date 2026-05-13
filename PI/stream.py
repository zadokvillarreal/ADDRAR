"""
stream.py — ADDRAR IV Vision + GPS Flask Server
Runs on Raspberry Pi 5 with Pi Camera 3 Wide.

Endpoints:
    /stream       — MJPEG video feed with detection overlay
    /detections   — latest YOLO detection JSON (polled by mission brain)
    /gps          — latest GPS fix JSON (polled by mission brain)

Architecture:
    1 inference thread:  capture → cv2.dnn YOLO → tracker → /detections
                         + conditional JPEG encode when viewer connected
    1 GPS thread:        gpsd → /gps
    Flask threads:       cheap JSON + MJPEG-yield only

    NOTE on inference engine: tried onnxruntime CPU EP on Pi 5 and it ran
    ~700ms/frame (1.4 fps) vs cv2.dnn's ~280ms/frame (3.5 fps). The aarch64
    onnxruntime pip wheel doesn't ship with the same NEON optimizations
    that opencv-python's dnn module has. Sticking with cv2.dnn until/unless
    we ship a hand-built onnxruntime with --use_acl --use_armnn flags.

Dependencies:
    pip install flask opencv-python-headless numpy gps3
    sudo apt install python3-picamera2 libcamera-apps gpsd gpsd-clients
"""

import cv2
import numpy as np
import time
import threading
from flask import Flask, Response, jsonify

# ============================
# Configuration
# ============================

MODEL_PATH = "models/ADDRAR_demo_trash_detector.onnx"
CONFIDENCE_THRESHOLD = 0.08
NMS_THRESHOLD = 0.5
INPUT_SIZE = (640, 640)            # demo model expects 640x640 — do not change
IMAGE_WIDTH = 640
IMAGE_HEIGHT = 480
CLASS_NAMES = ["foam", "glass_bottle", "plastic_bag", "plastic_cup", "unknown"]

JPEG_QUALITY = 70

# Hit-streak tracker
from tracker import HitStreakTracker
_tracker = HitStreakTracker()

# ============================
# Flask App
# ============================

app = Flask(__name__)

# ============================
# Shared State
# ============================

_latest_detection = {
    "detected": False,
    "x_centroid": None,
    "y_centroid": None,
    "confidence": None,
    "class_name": None,
    "class_id": None,
    "tracker_active": False,
    "track_id": 0,
    "coasting": False,
    "locked": False,
    "hit_count": 0,
    "miss_count": 0,
    "track_age_sec": 0.0,
    "low_confidence": False,
    "raw_detection_count": 0,
    "home_marker": None,
    "updated_at": 0.0
}

_latest_gps = {
    "valid": False,
    "lat": None,
    "lon": None,
    "track": None,
    "speed_ms": None,
    "updated_at": 0.0
}

# Annotated JPEG slot for /stream viewers — only built when viewers connected
_annotated_lock = threading.Lock()
_annotated_jpeg = None
_annotated_seq = 0   # increments every new JPEG so MJPEG yields only fresh frames

# Viewer counter — JPEG encode only happens when > 0
_viewer_count = 0
_viewer_lock = threading.Lock()


# ============================
# Camera
# ============================

def _init_camera():
    from picamera2 import Picamera2
    from libcamera import controls
    picam2 = Picamera2()
    config = picam2.create_preview_configuration(
        main={"size": (IMAGE_WIDTH, IMAGE_HEIGHT), "format": "RGB888"}
    )
    picam2.configure(config)
    picam2.start()
    time.sleep(1.0)

    # Marina tuning — water surface debris, bright outdoor light.
    # Tune LensPosition / ExposureValue / AnalogueGain at the marina if needed.
    picam2.set_controls({
        # Lock focus to ~1.5m (water surface ahead of boat). Autofocus was
        # hunting on horizon/sky and leaving near-water debris blurry.
        "AfMode":         controls.AfModeEnum.Manual,
        "LensPosition":   0.67,        # 1 / distance_m  → 1/1.5m ≈ 0.67
        # Pull exposure DOWN to keep bright water from blowing out and
        # swallowing debris. Negative EV underexposes; debris stands out
        # darker against bright water.
        "AeEnable":       True,
        "AeMeteringMode": controls.AeMeteringModeEnum.CentreWeighted,
        "ExposureValue":  -0.7,
        # Lock white balance to daylight — auto-WB drifts on water reflections.
        "AwbEnable":      True,
        "AwbMode":        controls.AwbModeEnum.Daylight,
        # Crispen edges — small debris has very weak edges on water.
        "Sharpness":      2.0,
        "Contrast":       1.3,
        "Saturation":     1.1,
        "NoiseReductionMode": controls.draft.NoiseReductionModeEnum.Off,
    })
    time.sleep(0.5)
    print("[CAMERA] Pi Camera 3 Wide started with marina tuning.")
    return picam2


# ============================
# YOLO model (cv2.dnn — fastest on Pi 5 for this model)
# ============================

def _init_model():
    net = cv2.dnn.readNetFromONNX(MODEL_PATH)
    print(f"[MODEL] Loaded {MODEL_PATH} via cv2.dnn")
    return net


def _run_detection(frame, net):
    """Run cv2.dnn YOLO. Returns (boxes, confidences, class_ids, indices) in image coords."""
    blob = cv2.dnn.blobFromImage(frame, 1/255.0, INPUT_SIZE, swapRB=True, crop=False)
    net.setInput(blob)
    outputs = net.forward()

    if outputs.ndim == 3:
        outputs = outputs[0]
    if outputs.shape[0] < outputs.shape[1]:
        outputs = outputs.T

    boxes = []
    confidences = []
    class_ids = []

    h_scale = IMAGE_HEIGHT / INPUT_SIZE[1]
    w_scale = IMAGE_WIDTH / INPUT_SIZE[0]

    for row in outputs:
        if len(row) > 5:
            scores = row[4:]
            class_id = int(np.argmax(scores))
            conf = float(scores[class_id])
        else:
            conf = float(row[4])
            class_id = 0

        if conf < CONFIDENCE_THRESHOLD:
            continue

        cx, cy, w, h = row[0], row[1], row[2], row[3]
        x = int((cx - w / 2) * w_scale)
        y = int((cy - h / 2) * h_scale)
        w = int(w * w_scale)
        h = int(h * h_scale)

        boxes.append([x, y, w, h])
        confidences.append(conf)
        class_ids.append(class_id)

    indices = cv2.dnn.NMSBoxes(boxes, confidences, CONFIDENCE_THRESHOLD, NMS_THRESHOLD)
    if isinstance(indices, np.ndarray):
        indices = indices.flatten().tolist()
    elif len(indices) > 0 and isinstance(indices[0], (list, np.ndarray)):
        indices = [int(i[0]) for i in indices]
    else:
        indices = list(indices)
    return boxes, confidences, class_ids, indices


# ============================
# Single inference thread
# ============================

def _inference_loop(camera, net):
    global _annotated_jpeg, _annotated_seq

    while True:
        frame = camera.capture_array()
        if frame is None:
            time.sleep(0.005)
            continue

        # Inference
        boxes, confidences, class_ids, indices = _run_detection(frame, net)

        # Build detection list for tracker (all NMS-surviving boxes)
        dets = [(tuple(boxes[i]), float(confidences[i]), int(class_ids[i])) for i in indices]
        _tracker.update(dets)
        emitted = _tracker.emit()

        if emitted is not None:
            cid = emitted["class_id"]
            cname = CLASS_NAMES[cid] if 0 <= cid < len(CLASS_NAMES) else "unknown"
            _latest_detection.update({
                "detected":       True,
                "x_centroid":     emitted["x_centroid"],
                "y_centroid":     emitted["y_centroid"],
                "confidence":     emitted["confidence"],
                "class_name":     cname,
                "class_id":       cid,
                "tracker_active": True,
                "track_id":       emitted["track_id"],
                "coasting":       emitted["coasting"],
                "locked":         emitted.get("locked", False),
                "hit_count":      emitted["hit_count"],
                "miss_count":     emitted["miss_count"],
                "track_age_sec":  emitted["track_age_sec"],
                "low_confidence": False,
                "raw_detection_count": len(indices),
                "updated_at":     time.time(),
            })
        else:
            tentative = _tracker.has_tentative() or len(indices) > 0
            _latest_detection.update({
                "detected":       False,
                "x_centroid":     None,
                "y_centroid":     None,
                "confidence":     None,
                "class_name":     None,
                "class_id":       None,
                "tracker_active": False,
                "track_id":       0,
                "coasting":       False,
                "locked":         False,
                "hit_count":      0,
                "miss_count":     0,
                "track_age_sec":  0.0,
                "low_confidence": tentative,
                "raw_detection_count": len(indices),
                "updated_at":     time.time(),
            })

        # Conditional JPEG encode (only when /stream is being watched)
        with _viewer_lock:
            has_viewers = _viewer_count > 0

        if has_viewers:
            annotated = frame.copy()
            for track_id, bbox, coasting, locked in _tracker.all_confirmed_bboxes():
                bx, by, bw, bh = [int(v) for v in bbox]
                if locked:
                    color = (0, 215, 255)   # gold = LOCKED
                    thickness = 3
                    tag = f"#{track_id} LOCK"
                elif coasting:
                    color = (0, 200, 255)   # orange = coasting
                    thickness = 2
                    tag = f"#{track_id} coast"
                else:
                    color = (0, 255, 0)     # green = confirmed
                    thickness = 2
                    tag = f"#{track_id}"
                cv2.rectangle(annotated, (bx, by), (bx + bw, by + bh), color, thickness)
                cv2.putText(annotated, tag, (bx, by - 8),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)

            for i in indices:
                bx, by, bw, bh = boxes[i]
                cv2.rectangle(annotated, (bx, by), (bx + bw, by + bh), (80, 80, 80), 1)

            _, jpeg = cv2.imencode('.jpg', annotated, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
            with _annotated_lock:
                _annotated_jpeg = jpeg.tobytes()
                _annotated_seq += 1


# ============================
# GPS thread — robust against gps3 API drift
# ============================

def _gps_get(tpv, key):
    """gps3 returns TPV either as object or dict depending on version. Be robust."""
    if isinstance(tpv, dict):
        v = tpv.get(key, "n/a")
    else:
        v = getattr(tpv, key, "n/a")
    return v


def _gps_thread():
    try:
        from gps3 import agps3
    except ImportError:
        print("[GPS] gps3 not installed — GPS disabled. Run: pip install gps3")
        return

    gps_socket = agps3.GPSDSocket()
    data_stream = agps3.DataStream()
    try:
        gps_socket.connect()
        gps_socket.watch()
    except Exception as e:
        print(f"[GPS] Could not connect to gpsd: {e}")
        return

    print("[GPS] Thread started, listening to gpsd...")
    for new_data in gps_socket:
        if not new_data:
            continue
        try:
            data_stream.unpack(new_data)
        except Exception:
            continue

        # Newer gps3 puts TPV on data_stream as a dict-ish object.
        # Some versions raise AttributeError if TPV hasn't been seen yet.
        try:
            tpv = data_stream.TPV
        except AttributeError:
            continue
        if tpv is None:
            continue

        lat   = _gps_get(tpv, "lat")
        lon   = _gps_get(tpv, "lon")
        track = _gps_get(tpv, "track")
        speed = _gps_get(tpv, "speed")

        if lat not in (None, "n/a") and lon not in (None, "n/a"):
            try:
                _latest_gps.update({
                    "valid":    True,
                    "lat":      round(float(lat), 7),
                    "lon":      round(float(lon), 7),
                    "track":    round(float(track), 1) if track not in (None, "n/a") else None,
                    "speed_ms": round(float(speed), 2) if speed not in (None, "n/a") else None,
                    "updated_at": time.time(),
                })
            except (TypeError, ValueError):
                pass
        else:
            _latest_gps["valid"] = False
            _latest_gps["updated_at"] = time.time()


# ============================
# Flask Routes
# ============================

def _mjpeg_generator():
    global _viewer_count
    with _viewer_lock:
        _viewer_count += 1
    try:
        last_seq = -1
        while True:
            with _annotated_lock:
                seq = _annotated_seq
                jpeg = _annotated_jpeg
            if jpeg is not None and seq != last_seq:
                last_seq = seq
                yield (b'--frame\r\n'
                       b'Content-Type: image/jpeg\r\n\r\n' + jpeg + b'\r\n')
            else:
                time.sleep(0.03)
    finally:
        with _viewer_lock:
            _viewer_count = max(0, _viewer_count - 1)


@app.route("/stream")
def stream():
    return Response(_mjpeg_generator(),
                    mimetype='multipart/x-mixed-replace; boundary=frame')


@app.route("/detections")
def detections():
    data = dict(_latest_detection)
    data["age_sec"] = round(time.time() - data.get("updated_at", 0), 3)
    return jsonify(data)


@app.route("/gps")
def gps():
    data = dict(_latest_gps)
    data["age_sec"] = round(time.time() - data.get("updated_at", 0), 3)
    return jsonify(data)


@app.route("/")
def index():
    return """
    <html><head><title>ADDRAR IV</title></head>
    <body style="background:#111;color:#fff;font-family:monospace;text-align:center;padding:20px">
        <h1>ADDRAR IV — Live Feed</h1>
        <img src="/stream" style="max-width:100%;border:2px solid #0f0">
        <p><a href="/detections" style="color:#0f0">/detections</a> |
           <a href="/gps" style="color:#0f0">/gps</a></p>
    </body></html>
    """


# ============================
# Main
# ============================

if __name__ == "__main__":
    camera = _init_camera()
    net    = _init_model()

    threading.Thread(target=_inference_loop, args=(camera, net), daemon=True).start()
    threading.Thread(target=_gps_thread,     daemon=True).start()

    print("[STREAM] Starting Flask server on 0.0.0.0:5000")
    app.run(host="0.0.0.0", port=5000, threaded=True)
