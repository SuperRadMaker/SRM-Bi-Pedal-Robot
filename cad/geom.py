"""Small geometry helpers on top of build123d."""
from build123d import (Align, Box, Cylinder, Location, Plane, Polygon, Pos,
                       Rot, extrude)

_MIN = (Align.CENTER, Align.CENTER, Align.MIN)


def box(x0, x1, y0, y1, z0, z1):
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)


def cyl_x(y, z, x0, x1, r):
    return Pos(x0, y, z) * Rot(0, 90, 0) * Cylinder(r, x1 - x0, align=_MIN)


def cyl_y(x, z, y0, y1, r):
    return Pos(x, y0, z) * Rot(-90, 0, 0) * Cylinder(r, y1 - y0, align=_MIN)


def cyl_z(x, y, z0, z1, r):
    return Pos(x, y, z0) * Cylinder(r, z1 - z0, align=_MIN)


def prism_xy(pts, z0, z1):
    return extrude(Pos(0, 0, z0) * Polygon(*pts, align=None), z1 - z0, dir=(0, 0, 1))


def prism_xz(pts, y0, y1):
    """Polygon given as (x, z) points, extruded from y0 to y1."""
    pl = Plane(origin=(0, y0, 0), x_dir=(1, 0, 0), z_dir=(0, 1, 0))
    return extrude(pl * Polygon(*[(x, -z) for x, z in pts], align=None), y1 - y0, dir=(0, 1, 0))


def prism_yz(pts, x0, x1):
    """Polygon given as (y, z) points, extruded from x0 to x1."""
    pl = Plane(origin=(x0, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))
    return extrude(pl * Polygon(*pts, align=None), x1 - x0, dir=(1, 0, 0))


def frame(origin, x_dir, z_dir):
    """Location that maps the canonical XYZ frame onto the given axes."""
    return Location(Plane(origin=origin, x_dir=x_dir, z_dir=z_dir))


def about(point, axis, deg):
    """Rotation by deg about a line through point along a principal axis ('x' or 'y')."""
    r = Rot(deg, 0, 0) if axis == "x" else Rot(0, deg, 0)
    return Pos(*point) * r * Pos(*[-c for c in point])
