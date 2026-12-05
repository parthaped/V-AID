"""Solid-geometry helpers and a few shared numbers for cad/capstan_dog.py.

Lengths are millimetres, densities grams per cubic millimetre. Solids are manifold3d Manifolds; 2-D outlines are
shapely polygons, extruded into prisms along x or y.
"""
from __future__ import annotations

import math

import numpy as np
import trimesh
from manifold3d import CrossSection, Manifold, Mesh
from shapely.geometry import Point, box as sbox
from shapely.geometry.polygon import orient
from shapely.ops import unary_union

FOOT_R = 31.0
LEGS = {"FR": (1, -1), "FL": (1, 1), "BR": (-1, -1), "BL": (-1, 1)}     # sign of x, sign of y
DENSITY_PLA, FILL_LEG = 1.24e-3, 0.70
DENSITY_STEEL, DENSITY_AL, DENSITY_SILICONE = 7.85e-3, 2.70e-3, 1.10e-3
FOOT_CORE_R = 25.0               # printed core inside the silicone ball
CUT = 1.0                        # mm3: overlaps below this are facet noise


def rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0, 0], [0, c, -s, 0], [0, s, c, 0], [0, 0, 0, 1.0]])


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s, 0], [0, 1, 0, 0], [-s, 0, c, 0], [0, 0, 0, 1.0]])


def trans(v):
    m = np.eye(4)
    m[:3, 3] = v
    return m


def tf(m: Manifold, T) -> Manifold:
    return m.transform(np.asarray(T, float)[:3, :4])


def rings(poly):
    out = []
    for g in (poly.geoms if hasattr(poly, "geoms") else [poly]):
        g = orient(g, 1.0)
        out += [list(g.exterior.coords)[:-1]] + [list(r.coords)[:-1] for r in g.interiors]
    return out


def prism_y(poly, y0, y1):
    """A polygon drawn in (x, z), made into a solid from y0 to y1."""
    m = CrossSection(rings(poly)).extrude(y1 - y0)
    return m.rotate([90, 0, 0]).translate([0, y1, 0])


def prism_x(poly, x0, x1):
    """A polygon drawn in (y, z), made into a solid from x0 to x1."""
    m = CrossSection(rings(poly)).extrude(x1 - x0)
    return m.transform([[0, 0, 1, x0], [1, 0, 0, 0], [0, 1, 0, 0]])


def cyl_y(r, y0, y1, x=0.0, z=0.0, seg=48):
    return Manifold.cylinder(y1 - y0, r, circular_segments=seg).rotate([90, 0, 0]).translate([x, y1, z])


def cyl_x(r, x0, x1, y=0.0, z=0.0, seg=48):
    return Manifold.cylinder(x1 - x0, r, circular_segments=seg).transform([[0, 0, 1, x0], [1, 0, 0, y], [0, 1, 0, z]])


def circle(x, z, r):
    return Point(x, z).buffer(r, resolution=24)


def hull(*shapes):
    return unary_union(list(shapes)).convex_hull


def union(parts):
    parts = [p for p in parts if p is not None]
    out = parts[0]
    for p in parts[1:]:
        out = out + p
    return out


def to_tm(m: Manifold) -> trimesh.Trimesh:
    mesh = m.to_mesh()
    return trimesh.Trimesh(np.asarray(mesh.vert_properties)[:, :3], np.asarray(mesh.tri_verts), process=False)


def vol(a, b):
    return float((a ^ b).volume())


def bb_hit(p, q):
    """Do two bounding boxes (x0, y0, z0, x1, y1, z1) overlap?"""
    return p[0] < q[3] and q[0] < p[3] and p[1] < q[4] and q[1] < p[4] and p[2] < q[5] and q[2] < p[5]


# ================================================================== mass
def props(m: Manifold, density):
    t = to_tm(m)
    mp = t.mass_properties
    return float(mp["volume"]) * density, np.asarray(mp["center_mass"], float), np.asarray(mp["inertia"], float) * density


def combine(parts):
    """parts: (mass g, centre mm, inertia about that centre g mm2). Returns the same for the whole."""
    m = sum(p[0] for p in parts)
    c = sum(p[0] * p[1] for p in parts) / m
    inertia = np.zeros((3, 3))
    for mi, ci, ii in parts:
        r = ci - c
        inertia += ii + mi * ((r @ r) * np.eye(3) - np.outer(r, r))
    return m, c, inertia
