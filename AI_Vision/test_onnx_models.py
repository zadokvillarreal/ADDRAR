"""
Test all ADDRAR ONNX models on the 2026-04-28 NIR Pi scene dataset.

Inputs:
  - Models in /Users/zadokvillarreal/Desktop/ADDRAR Claude/AI_Vision/Models/*.onnx
  - Images in ~/Downloads/scene_analysis/2026-04-28/
  - Labels in ~/Downloads/scene_analysis/classifications.csv

Output:
  - ~/Downloads/onnx_model_report.csv
  - Ranked summary printed to terminal
"""

import csv, os, sys, time, json
from pathlib import Path
import numpy as np
import onnxruntime as ort
import onnx
from PIL import Image

MODELS_DIR = Path("/Users/zadokvillarreal/Desktop/ADDRAR Claude/AI_Vision/Models")
IMG_DIR = Path.home() / "Downloads/scene_analysis/2026-04-28"
LABELS_CSV = Path.home() / "Downloads/scene_analysis/classifications.csv"
REPORT_CSV = Path.home() / "Downloads/onnx_model_report.csv"

CONF_THRESHOLD = 0.25
IOU_THRESHOLD = 0.45
WILDLIFE_NAMES = {"bird", "jelly fish", "jellyfish", "turtle"}


def letterbox(img: Image.Image, size=640):
    w, h = img.size
    r = min(size / w, size / h)
    nw, nh = int(round(w * r)), int(round(h * r))
    img = img.resize((nw, nh), Image.BILINEAR)
    canvas = Image.new("RGB", (size, size), (114, 114, 114))
    canvas.paste(img, ((size - nw) // 2, (size - nh) // 2))
    arr = np.asarray(canvas, dtype=np.float32) / 255.0
    arr = arr.transpose(2, 0, 1)[None, ...]  # NCHW
    return arr


def nms(boxes, scores, iou_thr):
    if len(boxes) == 0:
        return []
    boxes = np.asarray(boxes)
    scores = np.asarray(scores)
    order = scores.argsort()[::-1]
    keep = []
    while order.size > 0:
        i = order[0]
        keep.append(i)
        if order.size == 1:
            break
        xx1 = np.maximum(boxes[i, 0], boxes[order[1:], 0])
        yy1 = np.maximum(boxes[i, 1], boxes[order[1:], 1])
        xx2 = np.minimum(boxes[i, 2], boxes[order[1:], 2])
        yy2 = np.minimum(boxes[i, 3], boxes[order[1:], 3])
        w = np.maximum(0.0, xx2 - xx1)
        h = np.maximum(0.0, yy2 - yy1)
        inter = w * h
        a_i = (boxes[i, 2] - boxes[i, 0]) * (boxes[i, 3] - boxes[i, 1])
        a_o = (boxes[order[1:], 2] - boxes[order[1:], 0]) * (boxes[order[1:], 3] - boxes[order[1:], 1])
        iou = inter / (a_i + a_o - inter + 1e-9)
        order = order[1:][iou < iou_thr]
    return keep


def decode_yolo(raw, num_classes, conf_thr=CONF_THRESHOLD, iou_thr=IOU_THRESHOLD):
    # raw shape: [1, 4+nc, 8400] -> transpose to [8400, 4+nc]
    pred = raw[0].T  # (8400, 4+nc)
    cls_scores = pred[:, 4:4 + num_classes]
    cls_id = cls_scores.argmax(axis=1)
    cls_conf = cls_scores.max(axis=1)
    mask = cls_conf >= conf_thr
    if not mask.any():
        return [], [], []
    pred = pred[mask]
    cls_id = cls_id[mask]
    cls_conf = cls_conf[mask]
    # Convert xywh -> xyxy
    cx, cy, w, h = pred[:, 0], pred[:, 1], pred[:, 2], pred[:, 3]
    boxes = np.stack([cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2], axis=1)
    keep = nms(boxes, cls_conf, iou_thr)
    return boxes[keep], cls_conf[keep], cls_id[keep]


def model_class_names(onnx_path: Path):
    m = onnx.load(str(onnx_path))
    md = {p.key: p.value for p in m.metadata_props}
    raw = md.get("names", "{}")
    # YOLO stores as a dict-string like "{0: 'foam', 1: 'glass_bottle'}"
    try:
        names = json.loads(raw.replace("'", '"'))
        names = {int(k): v for k, v in names.items()}
    except Exception:
        try:
            names = eval(raw, {"__builtins__": {}}, {})
            names = {int(k): str(v) for k, v in names.items()}
        except Exception:
            names = {}
    return names


def load_labels():
    labels = {}
    with open(LABELS_CSV) as f:
        for row in csv.DictReader(f):
            labels[row["filename"]] = row["class"]
    return labels


def evaluate_model(onnx_path: Path, labels: dict):
    print(f"\n=== {onnx_path.name} ===", flush=True)
    sess = ort.InferenceSession(str(onnx_path), providers=["CPUExecutionProvider"])
    in_name = sess.get_inputs()[0].name
    out_shape = sess.get_outputs()[0].shape  # [1, 4+nc, 8400]
    nc = int(out_shape[1]) - 4

    names = model_class_names(onnx_path)
    debris_ids = {i for i, n in names.items() if n.lower() not in WILDLIFE_NAMES}
    print(f"  classes: {names}")
    print(f"  debris ids: {sorted(debris_ids)}")

    counts = {"water_debris": 0, "water_no_debris": 0, "no_water": 0}
    hits = {"water_debris": 0, "water_no_debris": 0, "no_water": 0}
    confs = {"water_debris": [], "water_no_debris": [], "no_water": []}
    latencies = []

    img_files = sorted(IMG_DIR.glob("*.jpg"))
    for i, img_path in enumerate(img_files):
        gt = labels.get(img_path.name)
        if gt not in counts:
            continue
        counts[gt] += 1
        try:
            img = Image.open(img_path).convert("RGB")
        except Exception:
            continue
        arr = letterbox(img, 640)
        # INT8 models still take float32 input (Q/DQ wrappers)
        arr = arr.astype(np.float32)
        t0 = time.perf_counter()
        out = sess.run(None, {in_name: arr})[0]
        latencies.append((time.perf_counter() - t0) * 1000)

        boxes, scores, cls_ids = decode_yolo(out, nc)
        # Filter to debris-only detections
        if len(cls_ids) > 0:
            keep_mask = np.array([cid in debris_ids for cid in cls_ids])
            scores = scores[keep_mask]

        if len(scores) > 0 and scores.max() >= CONF_THRESHOLD:
            hits[gt] += 1
            confs[gt].append(float(scores.max()))

        if (i + 1) % 100 == 0:
            print(f"  ...{i+1}/{len(img_files)}", flush=True)

    def safe_div(a, b):
        return (a / b) if b > 0 else 0.0

    def avg(xs):
        return float(np.mean(xs)) if xs else 0.0

    summary = {
        "model": onnx_path.name,
        "size_mb": round(onnx_path.stat().st_size / 1e6, 1),
        "n_water_debris": counts["water_debris"],
        "tpr_water_debris": round(safe_div(hits["water_debris"], counts["water_debris"]), 4),
        "n_water_no_debris": counts["water_no_debris"],
        "fpr_water": round(safe_div(hits["water_no_debris"], counts["water_no_debris"]), 4),
        "n_no_water": counts["no_water"],
        "fpr_land": round(safe_div(hits["no_water"], counts["no_water"]), 4),
        "avg_conf_debris": round(avg(confs["water_debris"]), 3),
        "avg_conf_water_fp": round(avg(confs["water_no_debris"]), 3),
        "avg_latency_ms": round(avg(latencies), 1),
        "n_classes": nc,
    }
    print(f"  TPR(debris)={summary['tpr_water_debris']:.2%}  "
          f"FPR(water)={summary['fpr_water']:.2%}  "
          f"FPR(land)={summary['fpr_land']:.2%}  "
          f"latency={summary['avg_latency_ms']}ms")
    return summary


def main():
    if not LABELS_CSV.exists():
        sys.exit(f"Missing labels: {LABELS_CSV}")
    if not IMG_DIR.exists():
        sys.exit(f"Missing images: {IMG_DIR}")

    labels = load_labels()
    n = sum(1 for v in labels.values() if v in {"water_debris", "water_no_debris", "no_water"})
    print(f"Loaded {len(labels)} labels ({n} usable).")

    models = sorted(MODELS_DIR.glob("*.onnx"))
    print(f"Found {len(models)} models.")

    rows = []
    for m in models:
        try:
            rows.append(evaluate_model(m, labels))
        except Exception as e:
            print(f"  FAILED: {e}")

    fields = list(rows[0].keys())
    with open(REPORT_CSV, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(rows)

    # Ranked summary: TPR (with FPR-water<=0.30 penalty) - FPR-water - 2*FPR-land
    def score(r):
        return r["tpr_water_debris"] - r["fpr_water"] - 2 * r["fpr_land"]

    rows_sorted = sorted(rows, key=score, reverse=True)
    print("\n" + "=" * 100)
    print(f"{'MODEL':<42} {'TPR':>7} {'FPR-W':>7} {'FPR-L':>7} {'CONF':>6} {'MS':>6} {'SCORE':>7}")
    print("=" * 100)
    for r in rows_sorted:
        print(f"{r['model']:<42} "
              f"{r['tpr_water_debris']:>6.1%} "
              f"{r['fpr_water']:>6.1%} "
              f"{r['fpr_land']:>6.1%} "
              f"{r['avg_conf_debris']:>6.2f} "
              f"{r['avg_latency_ms']:>5.0f} "
              f"{score(r):>7.3f}")
    print("=" * 100)
    print(f"\nFull report: {REPORT_CSV}")


if __name__ == "__main__":
    main()
