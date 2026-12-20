"""Occupancy grids for the 2D surrogate: the packaged ROS map and random obstacle maps.

Pure numpy (Python 3.8 compatible): the ROS node imports this package inside the
container, where gymnasium and torch are not installed.

Conventions follow ROS map_server: cell (row 0, col 0) of the stored image is the
top-left; world x grows with the column, world y grows upwards (towards row 0).
Internally the grid is flipped so that grid[i, j] is the cell at
x = origin_x + (j + 0.5) * res, y = origin_y + (i + 0.5) * res.
"""
import os
import math
import numpy as np

DATA_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'data')


def _read_pgm(path):
    with open(path, 'rb') as f:
        data = f.read()
    # header: magic, optional comments, width height, maxval
    tokens = []
    idx = 0
    while len(tokens) < 4:
        while data[idx:idx + 1].isspace():
            idx += 1
        if data[idx:idx + 1] == b'#':
            while data[idx:idx + 1] not in (b'\n', b''):
                idx += 1
            continue
        start = idx
        while not data[idx:idx + 1].isspace():
            idx += 1
        tokens.append(data[start:idx])
    idx += 1  # single whitespace after maxval
    if tokens[0] != b'P5':
        raise ValueError('only binary PGM (P5) supported')
    w, h = int(tokens[1]), int(tokens[2])
    return np.frombuffer(data[idx:idx + w * h], dtype=np.uint8).reshape(h, w)


def _read_yaml_simple(path):
    """Tiny parser for map_server yaml files (avoids a yaml dependency in the container)."""
    out = {}
    with open(path) as f:
        for line in f:
            line = line.split('#')[0].strip()
            if not line or ':' not in line:
                continue
            k, v = line.split(':', 1)
            v = v.strip()
            if v.startswith('['):
                out[k.strip()] = [float(x) for x in v.strip('[]').split(',')]
            else:
                try:
                    out[k.strip()] = float(v)
                except ValueError:
                    out[k.strip()] = v
    return out


def distance_transform(occ, res):
    """Euclidean distance (m) from every cell centre to the nearest occupied cell centre.

    Uses scipy when available, otherwise a two-pass chamfer approximation (3-4 metric).
    """
    try:
        from scipy.ndimage import distance_transform_edt
        return distance_transform_edt(~occ) * res
    except ImportError:  # pragma: no cover - fallback for the container
        h, w = occ.shape
        inf = 1e9
        d = np.where(occ, 0.0, inf)
        a, b = 1.0, math.sqrt(2.0)
        for i in range(h):
            for j in range(w):
                if d[i, j] == 0:
                    continue
                m = d[i, j]
                if i > 0:
                    m = min(m, d[i - 1, j] + a)
                    if j > 0:
                        m = min(m, d[i - 1, j - 1] + b)
                    if j < w - 1:
                        m = min(m, d[i - 1, j + 1] + b)
                if j > 0:
                    m = min(m, d[i, j - 1] + a)
                d[i, j] = m
        for i in range(h - 1, -1, -1):
            for j in range(w - 1, -1, -1):
                m = d[i, j]
                if i < h - 1:
                    m = min(m, d[i + 1, j] + a)
                    if j > 0:
                        m = min(m, d[i + 1, j - 1] + b)
                    if j < w - 1:
                        m = min(m, d[i + 1, j + 1] + b)
                if j < w - 1:
                    m = min(m, d[i, j + 1] + a)
                d[i, j] = m
        return d * res


class OccupancyMap(object):
    """A 2D occupancy grid with ray casting and clearance queries.

    occ: bool array [ny, nx], True = obstacle. Unknown space counts as obstacle.
    """

    def __init__(self, occ, res, origin, name='map'):
        self.occ = np.ascontiguousarray(occ, dtype=bool)
        self.res = float(res)
        self.origin = (float(origin[0]), float(origin[1]))
        self.name = name
        self.ny, self.nx = self.occ.shape
        self._clear = distance_transform(self.occ, self.res)

    # ---------- construction ----------
    @classmethod
    def from_ros(cls, yaml_path):
        meta = _read_yaml_simple(yaml_path)
        img = _read_pgm(os.path.join(os.path.dirname(yaml_path), str(meta['image'])))
        p = img.astype(np.float64) / 255.0
        if int(meta.get('negate', 0)):
            p = 1.0 - p
        occ_prob = 1.0 - p
        occ = occ_prob > meta['occupied_thresh']
        unknown = (occ_prob >= meta['free_thresh']) & ~occ
        grid = np.flipud(occ | unknown)
        return cls(grid, meta['resolution'], meta['origin'][:2], name=os.path.basename(yaml_path))

    @classmethod
    def packaged(cls):
        """The map shipped with nav_pkg (copied to data/ so the bundle is self-contained)."""
        return cls.from_ros(os.path.join(DATA_DIR, 'map.yaml'))

    # ---------- queries ----------
    def world_to_cell(self, x, y):
        j = np.floor((np.asarray(x) - self.origin[0]) / self.res).astype(int)
        i = np.floor((np.asarray(y) - self.origin[1]) / self.res).astype(int)
        return i, j

    def cell_to_world(self, i, j):
        return (self.origin[0] + (np.asarray(j) + 0.5) * self.res,
                self.origin[1] + (np.asarray(i) + 0.5) * self.res)

    def clearance(self, x, y):
        """Distance (m) to the nearest obstacle cell; 0 outside the grid."""
        i, j = self.world_to_cell(x, y)
        inside = (i >= 0) & (i < self.ny) & (j >= 0) & (j < self.nx)
        out = np.zeros(np.shape(i))
        out[inside] = self._clear[i[inside], j[inside]] if np.ndim(i) else self._clear[i, j]
        return out if np.ndim(i) else float(out)

    def raycast(self, x, y, angles, max_range, step=None):
        """Range along each world angle until the first occupied cell (or max_range)."""
        step = step or self.res * 0.5
        angles = np.asarray(angles, dtype=np.float64)
        r = np.arange(step, max_range + step, step)
        px = x + np.outer(np.cos(angles), r)
        py = y + np.outer(np.sin(angles), r)
        i, j = self.world_to_cell(px, py)
        outside = (i < 0) | (i >= self.ny) | (j < 0) | (j >= self.nx)
        hit = outside.copy()
        ok = ~outside
        hit[ok] = self.occ[i[ok], j[ok]]
        first = np.where(hit.any(axis=1), hit.argmax(axis=1), len(r))
        ranges = np.where(first < len(r), r[np.minimum(first, len(r) - 1)] - 0.5 * step, max_range)
        return np.minimum(ranges, max_range)

    def free_cells(self, min_clearance):
        """World coordinates of all cells with at least min_clearance to obstacles."""
        i, j = np.nonzero(self._clear >= min_clearance)
        return np.stack(self.cell_to_world(i, j), axis=1)

    def reachable(self, start, goal, min_clearance):
        """Breadth-first search on cells with clearance >= min_clearance."""
        free = self._clear >= min_clearance
        si, sj = self.world_to_cell(*start)
        gi, gj = self.world_to_cell(*goal)
        if not (free[si, sj] and free[gi, gj]):
            return False
        seen = np.zeros_like(free)
        seen[si, sj] = True
        frontier = [(int(si), int(sj))]
        while frontier:
            nxt = []
            for a, b in frontier:
                if a == gi and b == gj:
                    return True
                for da, db in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                    c, d = a + da, b + db
                    if 0 <= c < self.ny and 0 <= d < self.nx and free[c, d] and not seen[c, d]:
                        seen[c, d] = True
                        nxt.append((c, d))
            frontier = nxt
        return False


class RandomMapGenerator(object):
    """Rectangular rooms with random boxes and round pillars (walls 0.1 m)."""

    def __init__(self, res=0.05, size_range=(4.0, 9.0), n_obstacles=(3, 12),
                 box_size=(0.2, 1.0), pillar_radius=(0.1, 0.3)):
        self.res = res
        self.size_range = size_range
        self.n_obstacles = n_obstacles
        self.box_size = box_size
        self.pillar_radius = pillar_radius

    def sample(self, rng):
        w = rng.uniform(*self.size_range)
        h = rng.uniform(*self.size_range)
        nx, ny = int(round(w / self.res)) + 4, int(round(h / self.res)) + 4
        occ = np.zeros((ny, nx), dtype=bool)
        t = 2  # wall thickness in cells
        occ[:t, :] = occ[-t:, :] = True
        occ[:, :t] = occ[:, -t:] = True
        jj, ii = np.meshgrid(np.arange(nx), np.arange(ny))
        n = rng.integers(self.n_obstacles[0], self.n_obstacles[1] + 1)
        for _ in range(n):
            cx, cy = rng.uniform(0.5, w - 0.5), rng.uniform(0.5, h - 0.5)
            if rng.random() < 0.6:
                sx, sy = rng.uniform(*self.box_size), rng.uniform(*self.box_size)
                th = rng.uniform(0, math.pi)
                xs, ys = (jj + 0.5) * self.res - cx, (ii + 0.5) * self.res - cy
                u = math.cos(th) * xs + math.sin(th) * ys
                v = -math.sin(th) * xs + math.cos(th) * ys
                occ |= (np.abs(u) <= sx / 2) & (np.abs(v) <= sy / 2)
            else:
                r = rng.uniform(*self.pillar_radius)
                occ |= ((jj + 0.5) * self.res - cx) ** 2 + ((ii + 0.5) * self.res - cy) ** 2 <= r * r
        return OccupancyMap(occ, self.res, (0.0, 0.0), name='random')
