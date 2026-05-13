"""
test_tracker.py — offline validation for HitStreakTracker (multi-target API)

Scenarios cover the user's field failure modes:
  1. Clean continuous detection — confirms fast, never coasts.
  2. Flicker pattern (hit, miss, hit, miss, hit) — confirms and holds.
  3. Brief flash (1 hit then gone) — NEVER confirms.
  4. Confirmed + 12-frame gap — coasts then dies.
  5. Far-jump (distractor) — old track survives, new track tentative.
  6. Two simultaneous targets — both confirm; emit picks the one closest to bottom.
  7. Fast linear motion (low IoU between consecutive frames) — motion prediction
     keeps the track alive.
"""

import sys
sys.path.insert(0, "/Users/zadokvillarreal/Desktop/ADDRAR Claude/PI")

from tracker import HitStreakTracker, MISS_TTL_FRAMES, CONFIRM_HITS_NEEDED, CONFIRM_WINDOW


def run(name, sequence):
    """sequence is a list of detection-lists. Each frame: list of (box, conf, cid)."""
    print(f"\n=== {name} ===")
    t = HitStreakTracker()
    for i, dets in enumerate(sequence):
        t.update(dets)
        e = t.emit()
        n = len(dets)
        if e:
            tag = "COAST" if e["coasting"] else "HIT  "
            print(f"  f{i:02d}: in={n} dets  emit={tag} #{e['track_id']} "
                  f"conf={e['confidence']:.2f} hits={e['hit_count']} miss={e['miss_count']} "
                  f"bbox={e['bbox']}")
        else:
            tent = "TENT" if t.has_tentative() else "----"
            print(f"  f{i:02d}: in={n} dets  emit=NONE  state={tent}")


B  = (100, 100, 50, 50)
B2 = (300, 300, 50, 50)
B3 = (200, 380, 50, 50)   # closer to bottom of 480-tall frame

# 1: clean continuous
run("1. Clean continuous (10 hits)", [[(B, 0.7, 0)] for _ in range(10)])

# 2: flicker
flicker = [
    [(B, 0.6, 0)],
    [],
    [(B, 0.4, 0)],
    [],
    [(B, 0.5, 0)],
    [],
    [(B, 0.7, 0)],
    [(B, 0.6, 0)],
    [],
    [(B, 0.5, 0)],
]
run("2. Flicker hit-miss-hit-miss-hit (should confirm at f4 with 2-of-4)", flicker)

# 3: brief flash
run("3. Brief flash (1 hit, never returns)", [[(B, 0.6, 0)]] + [[] for _ in range(10)])

# 4: confirmed then long gap
run(f"4. Confirmed + {MISS_TTL_FRAMES+2}-frame gap (TTL={MISS_TTL_FRAMES})",
    [[(B, 0.7, 0)] for _ in range(5)] + [[] for _ in range(MISS_TTL_FRAMES + 2)])

# 5: far-jump distractor — old track should keep its IoU streak via prediction;
#    distractor becomes new tentative and never confirms (only 1 hit each frame).
jump = [[(B, 0.7, 0)] for _ in range(4)] + [[(B2, 0.7, 1)] for _ in range(4)]
run("5. Old track + distractor jump (old should stay, distractor stays tentative)", jump)

# 6: two targets simultaneously, B3 closer to bottom -> emit picks B3
two = [[(B, 0.7, 0), (B3, 0.65, 1)] for _ in range(6)]
run("6. Two confirmed targets — emit picks closest-to-bottom (B3)", two)

# 7: fast linear motion — bbox shifts 30 px/frame (typical for moving boat at 5 fps).
#    Static IoU would fail after ~2 frames. Motion prediction should keep it alive.
fast_seq = []
for i in range(8):
    box = (100 + i * 30, 100, 50, 50)
    fast_seq.append([(box, 0.7, 0)])
run("7. Fast linear motion (30 px/frame shift) — motion prediction must hold lock", fast_seq)
