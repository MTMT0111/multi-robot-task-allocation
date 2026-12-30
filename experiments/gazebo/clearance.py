"""Continuous centerline clearance to the static, closed boxes in scene.py."""

from math import floor, hypot, inf, isfinite


def _coordinates(values, size):
    try:
        values = tuple(values)
    except TypeError as exc:
        raise ValueError(f"expected {size} finite coordinates") from exc
    if len(values) != size or not all(type(v) in (int, float) and isfinite(v) for v in values):
        raise ValueError(f"expected {size} finite coordinates")
    return values


def _point_gap(x, y, left, bottom, right, top):
    return hypot(max(left - x, 0., x - right), max(bottom - y, 0., y - top))


class Clearance:
    """Index (xmin, ymin, xmax, ymax) rectangles in world meters.

    Subtract the body radius separately for a signed disc clearance. No
    obstacle inflation or assumption about the sampling period is needed.
    """

    _TILE = .125

    def __init__(self, boxes):
        self._boxes = tuple(_coordinates(box, 4) for box in boxes)
        if not self._boxes or any(l > r or b > t for l, b, r, t in self._boxes):
            raise ValueError("expected nonempty, ordered rectangles")
        self._near = {}

    def _candidates(self, x, y):
        # For a short segment starting in this tile, every point is within
        # R=one tile width of the center (sqrt(2)/2 + 1/4 < 1). If the
        # nearest box at the center is D away, a box beyond D+2R cannot
        # win anywhere on the segment, by the triangle inequality.
        size = self._TILE
        key = floor(x / size), floor(y / size)
        if key not in self._near:
            cx, cy = (key[0] + .5) * size, (key[1] + .5) * size
            gaps = [_point_gap(cx, cy, *box) for box in self._boxes]
            limit = min(gaps) + 2 * size
            if len(self._near) >= 4096:
                self._near.clear()
            self._near[key] = [box for box, gap in zip(self._boxes, gaps) if gap <= limit]
        return self._near[key]

    def distance(self, a, b):
        """Minimum distance in meters from the entire segment [a,b] to any box."""
        x, y = _coordinates(a, 2)
        u, v = _coordinates(b, 2)
        dx, dy = u - x, v - y
        length = hypot(dx, dy)
        boxes = self._candidates(x, y) if length <= self._TILE / 4 else self._boxes
        left, right = min(x, u), max(x, u)
        bottom, top = min(y, v), max(y, v)
        if dx == 0 or dy == 0:  # The segment itself is its bounding box.
            return min(hypot(max(l - right, 0., left - r), max(b - top, 0., bottom - t))
                       for l, b, r, t in boxes)

        best = inf
        for x0, y0, x1, y1 in boxes:
            lower = hypot(max(x0 - right, 0., left - x1), max(y0 - top, 0., bottom - y1))
            if lower >= best:
                continue
            if lower == 0:
                # Clip the line parameter to both coordinate slabs and [0,1].
                tx0, tx1 = (x0 - x) / dx, (x1 - x) / dx
                ty0, ty1 = (y0 - y) / dy, (y1 - y) / dy
                if max(0., min(tx0, tx1), min(ty0, ty1)) <= min(1., max(tx0, tx1), max(ty0, ty1)):
                    return 0.
            # For disjoint convex polygons a closest pair includes a vertex.
            # Check the segment endpoints, then projections of the four corners.
            best = min(best, _point_gap(x, y, x0, y0, x1, y1), _point_gap(u, v, x0, y0, x1, y1))
            for px, py in ((x0, y0), (x0, y1), (x1, y0), (x1, y1)):
                rx, ry = px - x, py - y
                if 0 < rx*dx + ry*dy < length*length:
                    best = min(best, abs(rx*dy - ry*dx) / length)
        return best
