"""Checks the Task 3 worked example and basic sanity cases (run: python -m pytest -q)."""
import numpy as np
from pixel_to_latlon import Camera, pixel_to_latlon

CAM = Camera.from_fov(1920, 1080, 10.0, 5.6)


def test_worked_example():
    la, lo, n, e = pixel_to_latlon(1500, 400, CAM, 15.384523, 73.8328562, 0.0, 1.0, -0.5, 260.0, 2.0)
    assert abs(n - 0.061) < 0.001 and abs(e + 0.019) < 0.001
    assert abs(la - 15.384523552) < 2e-9 and abs(lo - 73.832856025) < 2e-9


def test_centre_pixel_level_is_straight_below():
    la, lo, n, e = pixel_to_latlon(960, 540, CAM, 15.0, 73.0, 0.0, 0.0, 0.0, 0.0, 2.4)
    assert abs(n) < 1e-9 and abs(e) < 1e-9


def test_top_of_image_is_forward():
    _, _, n, e = pixel_to_latlon(960, 0, CAM, 15.0, 73.0, 0.0, 0.0, 0.0, 90.0, 2.0)
    assert e > 0 and abs(n) < 1e-9      # heading east: forward = east


def test_roundtrip_ecef():
    from pixel_to_latlon import geodetic_to_ecef, ecef_to_geodetic
    la, lo, h = ecef_to_geodetic(*geodetic_to_ecef(15.38, 73.83, 12.0))
    assert abs(la - 15.38) < 1e-11 and abs(lo - 73.83) < 1e-11 and abs(h - 12.0) < 1e-6
