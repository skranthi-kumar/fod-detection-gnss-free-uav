"""
pixel_to_latlon.py — map a detector pixel to WGS84 latitude/longitude (Task 3).

Chain
  1. pixel (u, v) -> undistorted normalised ray in the camera frame (pinhole + Brown-Conrady)
  2. camera frame -> vehicle body frame (mounting rotation R_bc, incl. boresight)
  3. body frame -> local NED with the INS roll, pitch, heading at the exposure instant
  4. camera position = antenna position + R_nb · lever arm
  5. intersect the ray with the runway plane (flat, optional cross-slope)
  6. local NED offset -> ECEF -> WGS84 (exact, no flat-earth shortcut)

Conventions
  Body frame: x forward, y right, z down (FRD).  NED navigation frame.
  Euler angles: heading (yaw) about z, then pitch about y, then roll about x (ZYX).
  Camera frame: x = image right, y = image down, z = optical axis.
  Default mounting (nadir camera, top of the image = vehicle forward):
      image right -> body right, image down -> body aft, optical axis -> body down.

Dependencies: numpy only.
"""
from __future__ import annotations
import numpy as np

# ---------- WGS84 ----------
_A = 6378137.0
_F = 1 / 298.257223563
_E2 = _F * (2 - _F)


def geodetic_to_ecef(lat_deg, lon_deg, h):
    lat, lon = np.radians(lat_deg), np.radians(lon_deg)
    n = _A / np.sqrt(1 - _E2 * np.sin(lat) ** 2)
    return np.array([(n + h) * np.cos(lat) * np.cos(lon),
                     (n + h) * np.cos(lat) * np.sin(lon),
                     (n * (1 - _E2) + h) * np.sin(lat)])


def ecef_to_geodetic(x, y, z):
    """Bowring-initialised iteration; converges to < 1e-12 rad in a few steps."""
    lon = np.arctan2(y, x)
    p = np.hypot(x, y)
    lat = np.arctan2(z, p * (1 - _E2))
    for _ in range(10):
        n = _A / np.sqrt(1 - _E2 * np.sin(lat) ** 2)
        h = p / np.cos(lat) - n
        lat = np.arctan2(z, p * (1 - _E2 * n / (n + h)))
    n = _A / np.sqrt(1 - _E2 * np.sin(lat) ** 2)
    h = p / np.cos(lat) - n
    return np.degrees(lat), np.degrees(lon), h


def R_ned_to_ecef(lat_deg, lon_deg):
    lat, lon = np.radians(lat_deg), np.radians(lon_deg)
    sl, cl, so, co = np.sin(lat), np.cos(lat), np.sin(lon), np.cos(lon)
    return np.array([[-sl * co, -so, -cl * co],
                     [-sl * so,  co, -cl * so],
                     [ cl,      0.0, -sl]])


def ned_offset_to_geodetic(lat0, lon0, h0, ned):
    ecef = geodetic_to_ecef(lat0, lon0, h0) + R_ned_to_ecef(lat0, lon0) @ np.asarray(ned, float)
    return ecef_to_geodetic(*ecef)


# ---------- rotations ----------
def _rx(a): c, s = np.cos(a), np.sin(a); return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
def _ry(a): c, s = np.cos(a), np.sin(a); return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
def _rz(a): c, s = np.cos(a), np.sin(a); return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def R_body_to_ned(roll_deg, pitch_deg, heading_deg):
    return _rz(np.radians(heading_deg)) @ _ry(np.radians(pitch_deg)) @ _rx(np.radians(roll_deg))


R_BC_NADIR = np.array([[0.0, -1.0, 0.0],   # body x (fwd)   = -image y (image up)
                       [1.0,  0.0, 0.0],   # body y (right) =  image x
                       [0.0,  0.0, 1.0]])  # body z (down)  =  optical axis


# ---------- camera ----------
class Camera:
    """Pinhole camera with Brown-Conrady distortion (k1, k2, k3, p1, p2)."""

    def __init__(self, width, height, fx, fy, cx=None, cy=None, dist=(0, 0, 0, 0, 0)):
        self.w, self.h = width, height
        self.fx, self.fy = fx, fy
        self.cx = (width - 1) / 2 if cx is None else cx
        self.cy = (height - 1) / 2 if cy is None else cy
        self.k1, self.k2, self.k3, self.p1, self.p2 = dist

    @classmethod
    def from_fov(cls, width, height, hfov_deg, vfov_deg, **kw):
        fx = (width / 2) / np.tan(np.radians(hfov_deg) / 2)
        fy = (height / 2) / np.tan(np.radians(vfov_deg) / 2)
        return cls(width, height, fx, fy, cx=width / 2, cy=height / 2, **kw)

    def ray(self, u, v):
        """Unit ray in the camera frame for pixel (u, v); distortion removed iteratively."""
        xd, yd = (u - self.cx) / self.fx, (v - self.cy) / self.fy
        x, y = xd, yd
        for _ in range(20):
            r2 = x * x + y * y
            rad = 1 + self.k1 * r2 + self.k2 * r2 ** 2 + self.k3 * r2 ** 3
            dx = 2 * self.p1 * x * y + self.p2 * (r2 + 2 * x * x)
            dy = self.p1 * (r2 + 2 * y * y) + 2 * self.p2 * x * y
            x, y = (xd - dx) / rad, (yd - dy) / rad
        d = np.array([x, y, 1.0])
        return d / np.linalg.norm(d)


# ---------- the chain ----------
def pixel_to_latlon(u, v, cam: Camera, lat, lon, h_ellipsoid,
                    roll_deg, pitch_deg, heading_deg,
                    height_above_ground, lever_arm_body=(0.0, 0.0, 0.0),
                    R_bc=R_BC_NADIR, ground_normal_ned=(0.0, 0.0, -1.0)):
    """
    Geolocate pixel (u, v).

    lat, lon, h_ellipsoid : position of the navigation reference point (antenna / INS)
    height_above_ground   : height of that reference point above the runway plane, m
    lever_arm_body        : camera centre relative to the reference point, body FRD, m
    ground_normal_ned     : runway plane normal (default level ground)
    Returns (lat_deg, lon_deg, north_m, east_m) of the ground point.
    """
    R_nb = R_body_to_ned(roll_deg, pitch_deg, heading_deg)
    d_ned = R_nb @ (R_bc @ cam.ray(u, v))                       # ray in NED
    cam_ned = R_nb @ np.asarray(lever_arm_body, float)          # camera position from the reference point
    n = np.asarray(ground_normal_ned, float); n /= np.linalg.norm(n)
    ground_pt = np.array([0.0, 0.0, height_above_ground])        # a point on the plane, below the reference
    denom = n @ d_ned
    if abs(denom) < 1e-9:
        raise ValueError("ray parallel to the ground plane")
    t = n @ (ground_pt - cam_ned) / denom
    if t <= 0:
        raise ValueError("ground is behind the camera")
    hit = cam_ned + t * d_ned                                    # NED offset of the FOD from the reference point
    la, lo, _ = ned_offset_to_geodetic(lat, lon, h_ellipsoid, hit)
    return la, lo, hit[0], hit[1]


if __name__ == "__main__":
    # Worked example from the brief's figure
    cam = Camera.from_fov(1920, 1080, 10.0, 5.6)
    la, lo, n, e = pixel_to_latlon(1500, 400, cam, 15.384523, 73.8328562, 0.0,
                                   roll_deg=1.0, pitch_deg=-0.5, heading_deg=260.0,
                                   height_above_ground=2.0)
    print(f"FOD at {la:.9f} N, {lo:.9f} E  ({n*1000:.0f} mm north, {e*1000:.0f} mm east of the camera)")
