"""
basket_selection.py — Load-aware debris basket selection

Selects the optimal basket target based on:
  1. Debris position (proximity to each basket)
  2. Current load imbalance (bias toward the emptier side)

The load bias is a soft nudge — proximity still dominates unless
one basket is significantly heavier than the other.
"""

from geometry import get_basket_reference_positions
from config import IMAGE_WIDTH_PX, LOAD_BIAS_WEIGHT


def select_best_basket(x_centroid, load_bias_factor=0.0):
    """
    Determines the best basket to target for a detected debris item.

    Args:
        x_centroid (float): x-position of debris in image pixels
        load_bias_factor (float): from LoadEstimator.get_bias_factor()
            Positive → right is heavier → penalize right basket
            Negative → left is heavier → penalize left basket
            Range: [-1.0, 1.0]

    Returns:
        target_ref_x (float): pixel x of selected basket center
        basket_side (str): 'LEFT' or 'RIGHT'
    """
    left_ref_x, right_ref_x = get_basket_reference_positions()

    dist_left  = abs(x_centroid - left_ref_x)
    dist_right = abs(x_centroid - right_ref_x)

    # Convert bias factor to a pixel penalty on the heavier side.
    # bias_factor > 0 means right is heavier → add cost to right, reduce left.
    bias_px     = load_bias_factor * IMAGE_WIDTH_PX * LOAD_BIAS_WEIGHT
    dist_right += bias_px
    dist_left  -= bias_px

    if dist_left <= dist_right:
        return left_ref_x, "LEFT"
    else:
        return right_ref_x, "RIGHT"
