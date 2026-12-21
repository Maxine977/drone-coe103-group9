"""Flat, dotted court with painted lines. Synthetic feature matcher, not chip images."""
from dataclasses import dataclass
import math
import numpy as np


@dataclass(frozen=True)
class Court:
    # Only line width and the type of surface are supplied. Pitch and origin
    # are scenario parameters, never navigation landmarks.
    width_m: float = .01
    pitch_m: float = 5.
    dot_pitch_m: float = .04
    origin_m: tuple = (0., 0.)
    contrast: float = 3.
    quality: int = 118

    def __post_init__(self):
        if not (.0 <= self.width_m <= .05 and .2 <= self.pitch_m <= 20
                and .015 <= self.dot_pitch_m <= .25 and 0 <= self.contrast <= 10
                and 0 <= self.quality <= 255 and len(self.origin_m) == 2
                and all(math.isfinite(x) for x in self.origin_m)):
            raise ValueError('Invalid court dimensions, contrast or quality')


class CourtOptics:
    """Sample a fixed pattern at 125 Hz. Reuse its flow Jacobian between frames."""
    radius = math.tan(math.radians(21))  # 42 deg effective angle, circular approximation

    def __init__(self, spec, seed):
        self.spec = spec
        self.jitter = np.random.default_rng(seed).uniform(-.36, .36, (256, 256, 2))
        self.last = None
        self.quality = 0
        self.frames = self.with_line = self.weak = 0

    def features(self, pos, rot):
        # Intersect a bounding square with z=0, then project fixed floor dots.
        r = self.radius
        corners = np.array([[r, r, 1], [r, -r, 1], [-r, r, 1], [-r, -r, 1]]) @ rot.T
        if pos[2] > -.08 or min(corners[:, 2]) < .1:
            return None
        xy = pos[:2] - pos[2] * corners[:, :2] / corners[:, 2:]
        lo, hi = xy.min(axis=0), xy.max(axis=0)
        # Very oblique or distant footprints lie outside the model.
        if max(hi - lo) > 6:
            return None
        p = self.spec
        origin = np.array(p.origin_m)
        a, b = np.floor(lo / p.dot_pitch_m).astype(int), np.ceil(hi / p.dot_pitch_m).astype(int)
        i, j = np.mgrid[a[0]:b[0], a[1]:b[1]].reshape(2, -1)
        dots = (np.column_stack((i, j)) + .5 + self.jitter[i % 256, j % 256]) * p.dot_pitch_m
        # White paint covers dots. Zero width disables the line family.
        if p.width_m:
            d = (dots - origin + p.pitch_m / 2) % p.pitch_m - p.pitch_m / 2
            dots = dots[np.min(abs(d), axis=1) > p.width_m / 2]

        def project(points):
            xyz = (points - pos[:2]) @ rot[:2] - pos[2] * rot[2]
            return xyz[(xyz[:, 2] > 0) & (np.square(xyz[:, :2]).sum(axis=1) < (r * xyz[:, 2])**2)]

        xyz = project(dots)
        # Each dot gives two constraints. A straight edge only constrains
        # motion perpendicular to its projected tangent (aperture problem).
        weights = [np.tile([1., 0., 1.], (len(xyz), 1))]
        points = [xyz]
        step = -pos[2] * (2 * r / 35)  # one nominal sampling cell at nadir
        for axis in (0, 1):
            if not p.width_m or not p.contrast:
                break
            along = 1 - axis
            start = math.ceil((lo[axis] - origin[axis] - p.width_m / 2) / p.pitch_m)
            stop = math.floor((hi[axis] - origin[axis] + p.width_m / 2) / p.pitch_m)
            for k in range(start, stop + 1):
                centre = origin[axis] + k * p.pitch_m
                for edge in (centre - p.width_m / 2, centre + p.width_m / 2):
                    t = np.arange(math.ceil(lo[along] / step), math.ceil(hi[along] / step)) * step
                    line = np.empty((len(t), 2))
                    line[:, axis], line[:, along] = edge, t
                    pts = project(line)
                    if not len(pts):
                        continue
                    # Plane through the camera and the edge intersects the
                    # image in a line with normal (nx,ny).
                    n = np.cross(pts[0], rot[along])[:2]
                    nx, ny = n / np.linalg.norm(n)
                    w = (p.contrast * min(1., p.width_m / step))**2
                    weights.append(np.tile([nx*nx, nx*ny, ny*ny], (len(pts), 1)) * w)
                    points.append(pts)
        self.with_line += int(len(points) > 1)
        return np.vstack(points), np.vstack(weights)

    def refresh(self, pos, rot):
        self.frames += 1
        self.quality = 0
        features = self.features(pos, rot)
        if features is None:
            return None
        xyz, weights = features
        a, b, c = weights.T
        xx, xy, yy = weights.sum(axis=0)
        small = .5 * (xx + yy - math.hypot(xx - yy, 2 * xy))
        if small < 2:
            return None
        # The proxy tracks total texture, not the weak direction. It is not
        # a statement of the proprietary SQUAL transfer function.
        self.quality = round(self.spec.quality * min(1., (xx + yy) / 24))
        x, y, z = xyz.T
        u, v = x / z, y / z
        # [Vx, Vy, Vz, yaw rate] -> normalised image velocity.
        # Keep the same empirical pitch/roll term as the central-ray model.
        zero = np.zeros_like(z)
        fx = np.array([-1/z, zero, u/z, v])
        fy = np.array([zero, -1/z, v/z, -u])
        rhs = np.array([fx @ a + fy @ b, fx @ b + fy @ c])
        return np.linalg.solve([[xx, xy], [xy, yy]], rhs)

    def sample(self, plant, rot, tick):
        if self.last is None or tick - self.last >= 8:
            self.last = tick
            self.jac = self.refresh(plant.position + rot @ plant.camera, rot)
            self.weak += int(self.quality < 25)
        if self.jac is None:
            return np.zeros(2), 0
        rate = plant.omega
        lens = rot.T @ plant.velocity + np.cross(rate, plant.camera)
        flow = self.jac @ [*lens, rate[2]]
        flow += np.array([-rate[1], rate[0]]) * plant.p.flow_rotation_scale
        return flow / plant.p.flow_radians_per_count, self.quality
