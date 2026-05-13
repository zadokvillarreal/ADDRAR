# ADDRAR

**Autonomous Debris Detection & Removal Aquatic Robot**

A computer-vision-guided autonomous surface vehicle that detects floating trash on waterways and autonomously navigates to collect it. Built as my Mechanical Engineering senior capstone at Texas A&M University–Corpus Christi.

![ADDRAR field performance](performance_chart.png)

---

## What it does

- Streams live video from an onboard camera on a Raspberry Pi
- Runs an **ONNX object-detection model** to identify floating debris in real time
- Filters out land/wildlife false positives at the threshold layer
- A **multi-target tracker** with hit-streak logic stabilizes detections across frames
- A **PD steering controller** drives the vessel toward the target while a **phase-based search behavior** handles target loss
- Custom firmware on the motor controller translates steering commands to differential thrust
- All logic runs on-board the vessel — no tethered laptop

## Detection model

After targeted dataset curation and threshold tuning, the deployed ONNX model achieves:

| Metric                         | Value |
|--------------------------------|-------|
| True-positive rate (debris)    | **76.9%** |
| False-positive rate (on land)  | **4.2%**  |

The model was tested both on a held-out test set and validated through field captures of the vessel pursuing real waterway debris.

## Architecture

```
+--------------------------+        +--------------------------+
|   Raspberry Pi (PI/)     |        |   Motor Controller       |
|                          |        |   (Firmware/)            |
|   stream.py  -- frames   |        |                          |
|   tracker.py -- detect   |  USB   |   - reads steering cmds  |
|   onnxruntime + OpenCV   | -----> |   - differential thrust  |
|                          |        |   - voltage monitor      |
+------------+-------------+        +--------------------------+
             |
             v
+--------------------------+
|   Motion control loop    |
|   (Motion/)              |
|                          |
|   - basket selection     |
|   - PD steering          |
|   - search controller    |
|   - GPS interface        |
+--------------------------+
```

## Repository layout

| Path           | Contents |
|----------------|----------|
| `PI/`          | Pi-side vision: stream, ONNX inference, multi-target tracker |
| `Motion/`      | Mission-level control: steering, target selection, GPS, telemetry |
| `Firmware/`    | Arduino motor-controller sketches and bring-up tests |
| `AI_Vision/`   | ONNX model evaluation script |
| `make_chart.py`| Performance chart generator (shown above) |

## Stack

- **ML / Vision:** ONNX Runtime, OpenCV, Python
- **Embedded:** Raspberry Pi 4, Arduino-based motor controller
- **Control:** PD steering, phase-based target-loss search behavior
- **Comms:** Tailscale SSH for remote diagnostics

## About this repo

This is a curated public snapshot — videos, raw datasets, hardware credentials, and presentation material are kept private. The code here is the working software that runs on the vessel during field tests.

## Author

**Zadok Villarreal** — B.S. Mechanical Engineering, TAMU–Corpus Christi
