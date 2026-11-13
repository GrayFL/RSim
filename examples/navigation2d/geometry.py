"""Known-free grids, conservative point boundaries and timed planar scans."""
from dataclasses import dataclass
import math

import numpy as np
from scipy.ndimage import binary_dilation, distance_transform_edt, label, maximum_filter

from graphmap.pose import Pose


def yaw(pose):
    r = pose.rotation.as_matrix()
    return math.atan2(r[1, 0], r[0, 0])


def wrap(value):
    return (np.asarray(value) + np.pi) % (2*np.pi) - np.pi


def interpolate(poses, stamps):
    """Interpolate real odometry history; never extrapolate sensor motion."""
    times = np.array([frame.stamp_ns for frame in poses], dtype=np.int64)
    queries = np.atleast_1d(stamps).astype(np.int64)
    if len(times) < 2 or queries.min() < times[0] or queries.max() > times[-1]:
        raise LookupError('odometry does not cover the requested sensor interval')
    indexes = np.clip(np.searchsorted(times, queries, side='right'), 1, len(times)-1)
    gaps = times[indexes] - times[indexes-1]
    if np.any(gaps <= 0) or np.any(gaps > 150_000_000):
        raise LookupError('odometry has a gap across the sensor interval')
    fraction = (queries-times[indexes-1]) / gaps
    # Decode only the bracketing poses. A beam interval usually touches a few
    # samples, not the whole several-second graphmap history, at every tick.
    selected = np.unique(np.r_[indexes-1, indexes])
    values = np.array([[*poses[i].data.position[:2], yaw(poses[i].data)] for i in selected])
    first, last = values[np.searchsorted(selected, indexes-1)], values[np.searchsorted(selected, indexes)]
    result = first + (last-first)*fraction[:, None]
    result[:, 2] = first[:, 2] + wrap(last[:, 2]-first[:, 2])*fraction
    return result


def transform_xy(points, pose):
    points = np.asarray(points)
    return points @ pose.rotation.as_matrix()[:2, :2].T + pose.position[:2]


def scan_points(frame, poses, mount, correction, *, min_fraction=.5):
    data = frame.data
    if data['header']['frame_id'] != mount.ego_frame:
        raise ValueError('scan mount frame mismatch')
    ranges = np.asarray(data['ranges'])
    valid = np.isfinite(ranges) & (ranges >= data['range_min']) & (ranges <= data['range_max'])
    if valid.mean() < min_fraction:
        raise ValueError('too few valid scan beams')
    angle = data['angle_min'] + np.arange(len(ranges))*data['angle_increment']
    t = frame.stamp_ns + np.rint(np.arange(len(ranges))*data['time_increment']*1e9).astype(np.int64)
    robot = interpolate(poses, t[valid])
    beam = np.column_stack((ranges[valid]*np.cos(angle[valid]), ranges[valid]*np.sin(angle[valid]), np.zeros(valid.sum())))
    beam = mount.apply(beam)[:, :2]
    c, s = np.cos(robot[:, 2]), np.sin(robot[:, 2])
    points = robot[:, :2] + np.column_stack((c*beam[:, 0]-s*beam[:, 1], s*beam[:, 0]+c*beam[:, 1]))
    return transform_xy(points, correction)


@dataclass
class Grid:
    data: np.ndarray
    resolution: float
    origin: object
    frame: str

    @classmethod
    def from_value(cls, value, *, max_cells=1_000_000):
        data = np.asarray(value['data'], dtype=np.int8)
        if data.ndim != 2 or not data.size or data.size > max_cells:
            raise ValueError('grid size is empty or exceeds the configured bound')
        resolution = float(value['resolution'])
        if not math.isfinite(resolution) or resolution <= 0:
            raise ValueError('grid resolution must be positive')
        p, q = value['origin']['position'], value['origin']['orientation']
        xyz, xyzw = [p[k] for k in 'xyz'], [q[k] for k in 'xyzw']
        if not np.isfinite(xyz + xyzw).all() or abs(np.linalg.norm(xyzw)-1) > .01:
            raise ValueError('invalid grid origin')
        origin = Pose(position=xyz, rotation=xyzw,
                      wrd_frame=value['frame_id'], ego_frame='grid')
        if abs(origin.rotation.as_matrix()[2, 2]-1) > 1e-6:
            raise ValueError('navigation requires a planar grid origin')
        return cls(data.copy(), resolution, origin, value['frame_id'])

    @property
    def free(self):
        return (self.data >= 0) & (self.data <= 19)

    @property
    def cell_radius(self):
        return self.resolution / np.sqrt(2)

    def xy(self, rows, columns):
        return transform_xy((np.column_stack((columns, rows)) + .5)*self.resolution, self.origin)

    def cell(self, xy):
        local = (np.asarray(xy)-self.origin.position[:2]) @ self.origin.rotation.as_matrix()[:2, :2]
        col, row = np.floor(local/self.resolution).astype(int)
        if not (0 <= row < self.data.shape[0] and 0 <= col < self.data.shape[1]):
            raise ValueError('pose is outside the current mapped grid')
        return int(row), int(col)

    def boundary(self, *, unknown=True):
        blocked = ~self.free if unknown else self.data >= 20
        # Retain the blocked cells adjacent to traversable space. Their disks
        # cover the entire squares; full swept-body checks prevent crossing.
        edge = blocked & binary_dilation(~blocked, structure=np.ones((3, 3)))
        edge[[0, -1], :] |= blocked[[0, -1], :]
        edge[:, [0, -1]] |= blocked[:, [0, -1]]
        h, w = self.data.shape
        rr = np.r_[np.full(w, -1), np.full(w, h), np.arange(h), np.arange(h)]
        cc = np.r_[np.arange(w), np.arange(w), np.full(h, -1), np.full(h, w)]
        return np.vstack((self.xy(*np.nonzero(edge)), self.xy(rr, cc)))

    def bounds(self):
        h, w = self.data.shape
        corners = transform_xy(np.array([[0, 0], [w, 0], [w, h], [0, h]])*self.resolution, self.origin)
        return [corners[:, 0].min(), corners[:, 0].max(), corners[:, 1].min(), corners[:, 1].max()]

    def body_clear(self, pose, footprint, *, known=True):
        """Check containment, including a body deep inside an unknown region."""
        from dataclasses import replace
        padded = replace(footprint, length=footprint.length+2*footprint.margin,
                         width=footprint.width+2*footprint.margin, margin=0.)
        corners = padded.corners(pose)
        local = (corners-self.origin.position[:2]) @ self.origin.rotation.as_matrix()[:2, :2] / self.resolution
        lo, hi = np.floor(local.min(axis=0)).astype(int), np.floor(local.max(axis=0)).astype(int)
        if np.any(lo < 0) or hi[0] >= self.data.shape[1] or hi[1] >= self.data.shape[0]:
            return False
        rr, cc = np.mgrid[lo[1]:hi[1]+1, lo[0]:hi[0]+1]
        points = (self.xy(rr.ravel(), cc.ravel())-pose.position[:2]) @ pose.rotation.as_matrix()[:2, :2]
        inside = (abs(points[:, 0]-footprint.offset_x) <= padded.length/2+self.cell_radius) & (
                  abs(points[:, 1]) <= padded.width/2+self.cell_radius)
        permitted = self.free if known else self.data < 20
        return bool(np.all(permitted[rr.ravel()[inside], cc.ravel()[inside]]))

    def candidates(self, start, home, recipe, *, limit=12):
        free = self.free
        # The outside of an image is unknown, even when an edge cell is free.
        distance = distance_transform_edt(np.pad(free, 1))[1:-1, 1:-1]*self.resolution - self.cell_radius
        labels, _ = label(free)  # 4-connectivity excludes diagonal-only gaps.
        row, col = self.cell(start[:2])
        component = labels[row, col]
        if not component:
            raise ValueError('robot centre is not in known free space')
        from pyrobo import Footprint
        radius = Footprint(**recipe.footprint).radius + self.cell_radius
        peaks = distance == maximum_filter(distance, size=max(3, round(.4/self.resolution)))
        rr, cc = np.nonzero((labels == component) & peaks & (distance >= radius + recipe.goal_clearance))
        points = self.xy(rr, cc)
        result = []
        for i in np.argsort(-distance[rr, cc], kind='stable'):
            xy = points[i]
            travel = np.linalg.norm(xy-np.asarray(start[:2]))
            outside = (recipe.max_distance is not None and
                       np.linalg.norm(xy-np.asarray(home[:2])) > recipe.max_distance-radius)
            if (travel < recipe.min_goal_distance or outside
                    or any(np.linalg.norm(xy-np.asarray(p['goal'][:2])) < .4 for p in result)):
                continue
            heading = math.atan2(xy[1]-start[1], xy[0]-start[0])
            result.append(dict(goal=[*xy.tolist(), heading], clearance_m=float(distance[rr[i], cc[i]])))
            if len(result) >= limit:
                break
        return result
