"""
load_estimator.py — Debris load distribution tracker

Estimates how much debris has been collected on each side of the vessel.
Feeds a bias factor into basket selection so the system naturally
balances load across left and right collection baskets.

This is estimation only — not a physical scale.
"""

import time
from collections import deque


class LoadEstimator:

    def __init__(self, max_history=500):
        self.left_count  = 0
        self.right_count = 0
        self.history     = deque(maxlen=max_history)

    def log_collection(self, side: str, confidence: float):
        """
        Record a debris collection event.

        Args:
            side (str): 'LEFT' or 'RIGHT'
            confidence (float): detection confidence at time of collection
        """
        if side not in ("LEFT", "RIGHT"):
            raise ValueError(f"Invalid side: {side!r}. Must be 'LEFT' or 'RIGHT'.")

        if side == "LEFT":
            self.left_count += 1
        else:
            self.right_count += 1

        self.history.append({
            "time":       time.time(),
            "side":       side,
            "confidence": round(confidence, 3)
        })

    def get_counts(self):
        """Returns {'left': int, 'right': int}"""
        return {"left": self.left_count, "right": self.right_count}

    def get_imbalance(self):
        """
        Signed imbalance. Positive → right is heavier. Negative → left is heavier.
        """
        return self.right_count - self.left_count

    def get_bias_factor(self):
        """
        Normalized bias in [-1.0, 1.0].

        Positive → right basket is heavier → steer toward left basket.
        Negative → left basket is heavier → steer toward right basket.
        Zero → balanced.

        Used directly by basket_selection to penalize the heavier side.
        """
        total = self.left_count + self.right_count
        if total == 0:
            return 0.0
        return (self.right_count - self.left_count) / total

    def is_balanced(self, tolerance=0.15):
        """Returns True if imbalance is within tolerance fraction."""
        return abs(self.get_bias_factor()) <= tolerance

    def summary(self):
        return {
            "left_count":  self.left_count,
            "right_count": self.right_count,
            "imbalance":   self.get_imbalance(),
            "bias_factor": round(self.get_bias_factor(), 3)
        }

    def reset(self):
        self.left_count  = 0
        self.right_count = 0
        self.history.clear()
