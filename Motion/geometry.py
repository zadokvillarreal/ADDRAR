"""
geometry.py — Vessel geometry utilities

Converts physical measurements into image-space reference positions.
All values derived from config so geometry stays consistent everywhere.
"""

from config import IMAGE_WIDTH_PX, IMAGE_HEIGHT_PX, BASKET_OFFSET_PX


def get_basket_reference_positions():
    """
    Returns the image-space x-coordinates of the left and right baskets.

    Returns:
        (left_ref_x, right_ref_x): floats in pixel space
    """
    center_x = IMAGE_WIDTH_PX / 2
    return center_x - BASKET_OFFSET_PX, center_x + BASKET_OFFSET_PX


def get_image_center():
    """Returns (cx, cy) of the image frame."""
    return IMAGE_WIDTH_PX / 2, IMAGE_HEIGHT_PX / 2


def pixel_to_normalized(x, y):
    """
    Normalizes pixel coordinates to [-1, 1] range.
    Useful for future motor PWM scaling.
    """
    nx = (x - IMAGE_WIDTH_PX / 2) / (IMAGE_WIDTH_PX / 2)
    ny = (y - IMAGE_HEIGHT_PX / 2) / (IMAGE_HEIGHT_PX / 2)
    return nx, ny
