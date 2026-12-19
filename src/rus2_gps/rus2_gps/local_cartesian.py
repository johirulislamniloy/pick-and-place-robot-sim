#!/usr/bin/env python3
"""Exact WGS84 local East-North-Up <-> latitude/longitude conversion.

This mirrors ``GeographicLib::LocalCartesian`` (the implementation used by
``navsat_transform_node`` with ``use_local_cartesian: true``) without needing
the GeographicLib bindings.  It converts through Earth-Centered, Earth-Fixed
(ECEF) coordinates, so it is accurate over the whole local area
(sub-millimetre over tens of metres).

Conventions: ``east`` = +x, ``north`` = +y, ``up`` = +z, relative to the datum.
"""
import math

WGS84_A = 6378137.0
WGS84_F = 1.0 / 298.257223563
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)


def geodetic_to_ecef(lat_deg, lon_deg, h=0.0):
    lat = math.radians(lat_deg)
    lon = math.radians(lon_deg)
    sin_lat = math.sin(lat)
    cos_lat = math.cos(lat)
    n = WGS84_A / math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
    x = (n + h) * cos_lat * math.cos(lon)
    y = (n + h) * cos_lat * math.sin(lon)
    z = (n * (1.0 - WGS84_E2) + h) * sin_lat
    return x, y, z


def ecef_to_geodetic(x, y, z):
    lon = math.atan2(y, x)
    p = math.hypot(x, y)
    lat = math.atan2(z, p * (1.0 - WGS84_E2))
    h = 0.0
    for _ in range(12):
        sin_lat = math.sin(lat)
        n = WGS84_A / math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
        h = p / math.cos(lat) - n
        lat = math.atan2(z, p * (1.0 - WGS84_E2 * n / (n + h)))
    sin_lat = math.sin(lat)
    n = WGS84_A / math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
    h = p / math.cos(lat) - n
    return math.degrees(lat), math.degrees(lon), h


class Wgs84LocalCartesian:
    """Local tangent-plane conversion at a fixed WGS84 datum."""

    def __init__(self, lat0_deg, lon0_deg, h0=0.0):
        self.lat0_deg = float(lat0_deg)
        self.lon0_deg = float(lon0_deg)
        self.h0 = float(h0)
        self._x0, self._y0, self._z0 = geodetic_to_ecef(
            self.lat0_deg, self.lon0_deg, self.h0)
        self._rlat0 = math.radians(self.lat0_deg)
        self._rlon0 = math.radians(self.lon0_deg)
        self._sin_lat0 = math.sin(self._rlat0)
        self._cos_lat0 = math.cos(self._rlat0)
        self._sin_lon0 = math.sin(self._rlon0)
        self._cos_lon0 = math.cos(self._rlon0)

    def forward(self, lat_deg, lon_deg, h=0.0):
        """WGS84 lat/lon/height -> local (east, north, up) in metres."""
        x, y, z = geodetic_to_ecef(lat_deg, lon_deg, h)
        dx, dy, dz = x - self._x0, y - self._y0, z - self._z0
        east = -self._sin_lon0 * dx + self._cos_lon0 * dy
        north = (-self._sin_lat0 * self._cos_lon0 * dx
                 - self._sin_lat0 * self._sin_lon0 * dy
                 + self._cos_lat0 * dz)
        up = (self._cos_lat0 * self._cos_lon0 * dx
              + self._cos_lat0 * self._sin_lon0 * dy
              + self._sin_lat0 * dz)
        return east, north, up

    def reverse(self, east, north, up=0.0):
        """Local (east, north, up) -> WGS84 (lat_deg, lon_deg, height)."""
        dx = (-self._sin_lon0 * east
              - self._sin_lat0 * self._cos_lon0 * north
              + self._cos_lat0 * self._cos_lon0 * up)
        dy = (self._cos_lon0 * east
              - self._sin_lat0 * self._sin_lon0 * north
              + self._cos_lat0 * self._sin_lon0 * up)
        dz = self._cos_lat0 * north + self._sin_lat0 * up
        return ecef_to_geodetic(self._x0 + dx, self._y0 + dy, self._z0 + dz)


if __name__ == '__main__':
    lc = Wgs84LocalCartesian(23.8103000, 90.4125000, 0.0)
    for pt in [(0.0, 0.0), (2.0, 0.0), (0.0, 2.0), (-1.5, 1.0), (12.0, -7.0)]:
        lat, lon, h = lc.reverse(pt[0], pt[1], 0.0)
        e, n, u = lc.forward(lat, lon, h)
        print(f'({pt[0]:+6.2f},{pt[1]:+6.2f}) -> lat {lat:.9f} lon {lon:.9f}'
              f' -> ({e:+.6f},{n:+.6f}) err {math.hypot(e-pt[0], n-pt[1]):.2e} m')
