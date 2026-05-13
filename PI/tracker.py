"""
tracker.py — multi-target hit-streak tracker with motion prediction for ADDRAR IV

Wraps raw per-frame YOLO detections so the boat reacts to *tracks*, not flickers.

Lifecycle (per track):
    tentative   — first 1 hit, not yet emitted
    confirmed   — 2-of-4 frames hit; emitted as detected=True even on miss frames
    coasting    — confirmed track with no fresh detection this frame; predicted
                  bbox + ttl decrement
    dead        — ttl expired (no detection for MISS_TTL frames); track dropped

Tracks up to MAX_TRACKS targets simultaneously. Emits the confirmed track whose
bbox is closest to the bottom of the frame (closest to the boat physically).

Motion prediction: each frame the tracker shifts the bbox by the per-frame
centroid velocity computed over the last few frames. IoU matching uses the
predicted box, not the last-seen box — keeps lock on fast-moving targets at
low frame rates.
"""

import time


CONFIRM_HITS_NEEDED = 2        # hits within CONFIRM_WINDOW to promote tentative -> confirmed
CONFIRM_WINDOW      = 6        # rolling window length (frames) for hit counting
MISS_TTL_FRAMES     = 18       # frames a confirmed track survives without new detection
LOCKED_MISS_TTL     = 30       # frames a LOCKED track survives without detection (~3s @ 10fps)
LOCK_AFTER_EMITS    = 5        # consecutive emits before a confirmed track becomes LOCKED
IOU_MATCH_MIN       = 0.05     # min IoU for new detection to associate with a track
LOCKED_IOU_MIN      = 0.02     # looser match for already-locked tracks (don't lose them)
MAX_TRACKS          = 3        # max simultaneous tracks
VEL_SMOOTH          = 0.6      # EMA factor for centroid velocity (0=no smoothing, 1=frozen)


def _iou(a, b):
    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    ax2, ay2 = ax + aw, ay + ah
    bx2, by2 = bx + bw, by + bh
    ix1, iy1 = max(ax, bx), max(ay, by)
    ix2, iy2 = min(ax2, bx2), min(ay2, by2)
    iw, ih = max(0, ix2 - ix1), max(0, iy2 - iy1)
    inter = iw * ih
    union = aw * ah + bw * bh - inter
    return inter / union if union > 0 else 0.0


def _center(box):
    x, y, w, h = box
    return x + w / 2.0, y + h / 2.0


class _Track:
    __slots__ = ("track_id", "bbox", "conf", "class_id", "hits_window",
                 "misses", "confirmed", "locked", "emit_count",
                 "created_at", "vx", "vy")

    def __init__(self, track_id, box, conf, class_id):
        self.track_id   = track_id
        self.bbox       = box
        self.conf       = conf
        self.class_id   = class_id
        self.hits_window = [1]
        self.misses     = 0
        self.confirmed  = False
        self.locked     = False     # promoted to LOCKED after LOCK_AFTER_EMITS emits
        self.emit_count = 0         # consecutive emits as the chosen target
        self.created_at = time.time()
        self.vx         = 0.0
        self.vy         = 0.0

    def predicted_bbox(self):
        """bbox shifted by current velocity — used for IoU matching this frame."""
        x, y, w, h = self.bbox
        return (x + self.vx, y + self.vy, w, h)

    def coast(self):
        """Apply predicted motion to bbox during a miss frame."""
        x, y, w, h = self.bbox
        self.bbox = (x + self.vx, y + self.vy, w, h)
        self.misses += 1
        self._push_hit(0)

    def update_with(self, box, conf, class_id):
        """Detection matched this track — update bbox, velocity, conf."""
        old_cx, old_cy = _center(self.bbox)
        new_cx, new_cy = _center(box)
        new_vx = new_cx - old_cx
        new_vy = new_cy - old_cy
        # EMA-smooth velocity so single noisy frames don't blow up prediction
        self.vx = VEL_SMOOTH * self.vx + (1 - VEL_SMOOTH) * new_vx
        self.vy = VEL_SMOOTH * self.vy + (1 - VEL_SMOOTH) * new_vy
        self.bbox     = box
        self.conf     = conf
        self.class_id = class_id
        self.misses   = 0
        self._push_hit(1)
        if not self.confirmed and sum(self.hits_window) >= CONFIRM_HITS_NEEDED:
            self.confirmed = True

    def is_dead(self):
        ttl = LOCKED_MISS_TTL if self.locked else MISS_TTL_FRAMES
        return self.confirmed and self.misses >= ttl \
            or (not self.confirmed and self.misses >= 3)

    def _push_hit(self, h):
        self.hits_window.append(h)
        if len(self.hits_window) > CONFIRM_WINDOW:
            self.hits_window.pop(0)


class HitStreakTracker:
    """
    Multi-target hit-streak tracker with motion prediction.

    Use:
        t = HitStreakTracker()
        t.update([(box, conf, class_id), ...])   # list of detections this frame (or [])
        t.emit()                                  # closest-to-bottom confirmed track or None
    """

    def __init__(self):
        self._tracks   = []
        self._next_id  = 1

    # --------------------------------------------------------------
    # Update — called every frame with the list of detections
    # --------------------------------------------------------------
    def update(self, detections):
        """
        detections: list of (box, conf, class_id) tuples; box = (x, y, w, h).
                    Empty list means no detections this frame.
        """
        if not detections:
            # Coast every alive track
            for tr in self._tracks:
                tr.coast()
            self._reap_dead()
            return

        # Greedy IoU matching: each detection picks the best-matching track.
        # Locked tracks match FIRST so they don't get robbed by a closer/newer
        # detection that happens to overlap a different track better.
        unmatched = list(detections)
        matched_track_ids = set()

        ordered_tracks = sorted(self._tracks, key=lambda t: not t.locked)

        for tr in ordered_tracks:
            if not unmatched:
                break
            pred = tr.predicted_bbox()
            best_idx = -1
            best_iou = LOCKED_IOU_MIN if tr.locked else IOU_MATCH_MIN
            for i, (box, _, _) in enumerate(unmatched):
                iou = _iou(pred, box)
                if iou > best_iou:
                    best_iou = iou
                    best_idx = i
            if best_idx >= 0:
                box, conf, cid = unmatched.pop(best_idx)
                tr.update_with(box, conf, cid)
                matched_track_ids.add(tr.track_id)

        # Tracks that didn't match coast this frame
        for tr in self._tracks:
            if tr.track_id not in matched_track_ids:
                tr.coast()

        # Unmatched detections become new tentative tracks (cap at MAX_TRACKS)
        for box, conf, cid in unmatched:
            if len(self._tracks) >= MAX_TRACKS:
                break
            self._tracks.append(_Track(self._next_id, box, conf, cid))
            self._next_id += 1

        self._reap_dead()

    # --------------------------------------------------------------
    # Emit — closest-to-bottom confirmed track (= closest to boat)
    # --------------------------------------------------------------
    def emit(self):
        """
        Returns dict for /detections payload, or None when no confirmed track.

        Lock-on logic:
          * If any track is currently LOCKED and alive, emit it. Don't switch.
          * If no LOCKED track, pick the closest-to-bottom confirmed track
            (closest to the boat physically).
          * The emitted track gets emit_count++. After LOCK_AFTER_EMITS
            consecutive emits it becomes LOCKED.
          * Tracks that AREN'T emitted have their emit_count reset so a new
            track has to earn the lock from scratch.
        """
        confirmed = [tr for tr in self._tracks if tr.confirmed]
        if not confirmed:
            return None

        # Prefer a locked track if one exists
        locked = next((tr for tr in confirmed if tr.locked), None)
        if locked is not None:
            tr = locked
        else:
            def bbox_bottom(t):
                x, y, w, h = t.bbox
                return y + h
            tr = max(confirmed, key=bbox_bottom)

        # Bookkeeping: only the chosen track increments; others reset
        for other in confirmed:
            if other is tr:
                other.emit_count += 1
                if not other.locked and other.emit_count >= LOCK_AFTER_EMITS:
                    other.locked = True
            else:
                other.emit_count = 0

        x, y, w, h = tr.bbox
        cx = int(x + w / 2)
        cy = int(y + h / 2)
        return {
            "track_id":       tr.track_id,
            "x_centroid":     cx,
            "y_centroid":     cy,
            "bbox":           [int(x), int(y), int(w), int(h)],
            "confidence":     round(float(tr.conf), 3),
            "class_id":       int(tr.class_id),
            "hit_count":      sum(tr.hits_window),
            "miss_count":     tr.misses,
            "coasting":       tr.misses > 0,
            "locked":         tr.locked,
            "track_age_sec":  round(time.time() - tr.created_at, 2),
        }

    # --------------------------------------------------------------
    # Tentative — surface "we see something flickery" to mission brain
    # --------------------------------------------------------------
    def has_tentative(self):
        """True if any non-confirmed track is alive (used for low-confidence signal)."""
        return any(not tr.confirmed for tr in self._tracks)

    def all_confirmed_bboxes(self):
        """All confirmed track bboxes for debug overlay.
        Returns list of (track_id, bbox, coasting, locked)."""
        return [(tr.track_id, tr.bbox, tr.misses > 0, tr.locked)
                for tr in self._tracks if tr.confirmed]

    # --------------------------------------------------------------
    # Internal
    # --------------------------------------------------------------
    def _reap_dead(self):
        self._tracks = [tr for tr in self._tracks if not tr.is_dead()]
