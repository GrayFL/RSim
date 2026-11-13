"""Portable recipes and non-destructive RTAB database sessions."""
from dataclasses import asdict, dataclass, field
from datetime import datetime
import json
import math
from pathlib import Path
import sqlite3
import tempfile

from rsim.drivers.configuration import (absolute_name, from_config, mount_data,
    plain, positive, require_keys, source_reference)


ROOT = next(p for p in Path(__file__).resolve().parents
            if (p / 'pyproject.toml').is_file() and (p / 'rsim').is_dir())


@dataclass(frozen=True)
class Recipe:
    scan_mount: dict
    imu_mount: dict | None = None
    mode: str = 'odometry'
    estimator: str = 'fused'
    output: str = str(ROOT / 'assets/slam2d')
    database: str | None = None
    resume: bool = False
    initial_pose: list | None = None  # x, y, yaw in degrees, in the saved map
    prefix: str = '/rsim/slam2d'
    odom_frame: str = 'odom_2d'
    map_frame: str = 'map_2d'
    sources: dict = field(default_factory=dict)
    tf: dict = field(default_factory=dict)
    command_service: dict = field(default_factory=lambda: {'name': 'slam2d'})
    angle_masks: list = field(default_factory=list)
    icp: dict = field(default_factory=dict)
    fusion: dict = field(default_factory=dict)
    imu_options: dict = field(default_factory=dict)
    rtabmap: dict = field(default_factory=dict)
    input_timeout: float = .3
    startup_timeout: float = 30.
    backend_timeout: float = 15.
    schema_version: int = 1

    def __post_init__(self):
        if type(self.schema_version) is not int or self.schema_version != 1:
            raise ValueError('unsupported schema_version')
        if self.mode not in ('odometry', 'mapping', 'localization'):
            raise ValueError('mode must be odometry, mapping or localization')
        if self.estimator not in ('icp', 'fused'):
            raise ValueError('estimator must be icp or fused')
        if type(self.resume) is not bool or (self.resume and self.mode != 'mapping'):
            raise ValueError('resume is only supported in mapping mode')
        loaded = self.mode == 'localization' or self.resume
        if loaded != bool(self.database):
            raise ValueError('database is required only for localization or mapping with resume')
        if loaded and self.initial_pose is None:
            raise ValueError('saved-map runs require initial_pose: [x, y, yaw_deg]')
        if self.initial_pose is not None:
            if (len(self.initial_pose) != 3 or
                    any(type(v) not in (float, int) or not math.isfinite(v) for v in self.initial_pose)):
                raise ValueError('initial_pose must contain finite x, y, yaw_deg')
            if not loaded:
                raise ValueError('initial_pose is only for a saved map')
        absolute_name(self.prefix, 'prefix')
        for value in (self.input_timeout, self.startup_timeout, self.backend_timeout):
            positive(value, 'timeout')
        scan_mount = plain(mount_data(self.scan_mount, base='base_footprint'))
        object.__setattr__(self, 'scan_mount', scan_mount)
        frames = (self.odom_frame, self.map_frame, 'base_footprint', scan_mount['ego_frame'])
        if (any(not isinstance(f, str) or not f or f.startswith('/') for f in frames)
                or len(set(frames)) != len(frames)):
            raise ValueError('map, odometry, body and laser frames must be distinct')
        if self.mode == 'odometry' and self.estimator == 'fused' and self.imu_mount is None:
            raise ValueError('fused odometry requires imu_mount')
        if self.imu_mount is not None:
            object.__setattr__(self, 'imu_mount', plain(mount_data(self.imu_mount, base='base_footprint')))
        require_keys(self.sources, ('wheel', 'scan', 'imu', 'odom'), 'sources')
        sources = {}
        for name, kind, topic in (('wheel', 'odom', '/rsim/chassis/odom'),
                                 ('scan', 'scan', '/rsim/chassis/scan_raw'),
                                 ('imu', 'imu', '/rsim/chassis/imu/data'),
                                 ('odom', 'odom', '/rsim/chassis_odometry/filtered')):
            sources[name] = plain(source_reference(self.sources.get(name), kind=kind, default_topic=topic))
        object.__setattr__(self, 'sources', sources)
        tf = dict(topic=self.prefix+'/tf', static_topic=self.prefix+'/tf_static',
                  publish_odometry=True, publish_mount=True) | self.tf
        require_keys(tf, ('topic', 'static_topic', 'publish_odometry', 'publish_mount'), 'tf')
        for key in ('topic', 'static_topic'):
            absolute_name(tf[key], 'tf.'+key)
        for key in ('publish_odometry', 'publish_mount'):
            if type(tf[key]) is not bool:
                raise ValueError('tf.'+key+' must be boolean')
        object.__setattr__(self, 'tf', tf)
        from rsim.runtime.service import topic_prefix
        require_keys(self.command_service, ('name', 'transport'), 'command_service')
        topic_prefix(self.command_service.get('name', 'slam2d'))
        output = Path(self.output).expanduser().resolve()
        if not output.is_relative_to(ROOT / 'assets'):
            raise ValueError('output must be inside the project root assets directory')
        object.__setattr__(self, 'output', str(output))
        if self.database:
            object.__setattr__(self, 'database', str(Path(self.database).expanduser().resolve()))
        if self.angle_masks:
            from rsim.core import Component
            from rsim.components.scan_filter import AngularScanMask
            AngularScanMask(Component().signal('scan'), angle_masks=self.angle_masks)
        for name, parameters in (('icp', self.icp), ('rtabmap', self.rtabmap)):
            if not isinstance(parameters, dict):
                raise ValueError(f'{name} parameters must be a mapping')
            if any('/' in key and not isinstance(value, str) for key, value in parameters.items()):
                raise ValueError(f'{name} core parameters (names containing /) must be strings')
        if self.icp.get('Reg/Force3DoF', 'true') != 'true':
            raise ValueError('planar ICP requires Reg/Force3DoF: "true"')
        # Validate native recipes without starting ROS or creating any files.
        from rsim.drivers.scan_odometry import ScanOdometryFactory
        ScanOdometryFactory(mount=self.scan_mount, prefix=self.prefix,
            odom_frame=self.odom_frame, parameters=self.icp)
        if self.mode == 'odometry' and self.estimator == 'fused':
            from rsim.drivers.odometry import OdometryFactory
            OdometryFactory(imu_mount=self.imu_mount, parameters=self.fusion,
                imu_options=self.imu_options, prefix=self.prefix, world_frame=self.odom_frame)
        from rsim.adapters.ros2.arguments import GeneratedParameters
        if self.mode == 'odometry' and self.estimator == 'fused':
            from rsim.adapters.ros2.odometry import filter_parameters
            GeneratedParameters(filter_parameters(prefix=self.prefix + '/fusion',
                world_frame=self.odom_frame, body_frame='base_footprint', scan=True,
                parameters=self.fusion))
        GeneratedParameters(backend_parameters(self, '/unused/rtabmap.db'))

    @classmethod
    def from_config(cls, path, overrides=None):
        return from_config(cls, path, section='slam2d', overrides=overrides,
                           path_fields=('output', 'database'))


def backend_parameters(recipe, database):
    """Own the planar input, frame and persistence contracts; tune the rest."""
    parameters = {
        'Rtabmap/DetectionRate': '2', 'RGBD/LinearUpdate': '0.1',
        'RGBD/AngularUpdate': '0.05', 'RGBD/NeighborLinkRefining': 'true',
        'RGBD/ProximityBySpace': 'true', 'RGBD/ProximityPathMaxNeighbors': '1',
        'RGBD/ProximityMaxGraphDepth': '0',
        'RGBD/ProximityOdomGuess': 'true',
        'Icp/PointToPlane': 'true', 'Icp/PointToPlaneK': '10',
        'Icp/VoxelSize': '0.03', 'Icp/MaxCorrespondenceDistance': '0.2',
        'Icp/CorrespondenceRatio': '0.2', 'Grid/CellSize': '0.05',
        'Grid/RangeMin': '0.45', 'Grid/RangeMax': '12',
        'Grid/Scan2dUnknownSpaceFilled': 'false',
        'topic_queue_size': 30, 'sync_queue_size': 30,
        'approx_sync': True, 'approx_sync_max_interval': .1,
        'qos_scan': 2, 'qos_odom': 2, 'wait_for_transform': .2,
        # The latest-scan overlay otherwise overrides Scan2dUnknownSpaceFilled
        # and clears masked/no-return sectors out to Grid/RangeMax.
        'map_always_update': True, 'map_empty_ray_tracing': False,
        **recipe.rtabmap,
    }
    contract = {
        'frame_id': 'base_footprint', 'map_frame_id': recipe.map_frame,
        'odom_frame_id': '', 'subscribe_odom': True,
        'subscribe_scan': True, 'subscribe_scan_cloud': False,
        'subscribe_depth': False, 'subscribe_rgb': False,
        'subscribe_rgbd': False, 'subscribe_stereo': False,
        'subscribe_odom_info': False, 'gen_scan': False, 'gen_depth': False,
        'publish_tf': True, 'use_sim_time': False,
        'database_path': str(database),
        'Reg/Strategy': '1', 'Reg/Force3DoF': 'true',
        'Optimizer/Slam2D': 'true', 'Optimizer/GravitySigma': '0',
        'RGBD/CreateOccupancyGrid': 'true', 'Grid/Sensor': '0', 'Grid/3D': 'false',
        # RTAB ignores initial_pose in mapping mode. Resume localizes first,
        # then the boundary switches after a matched, non-identity odometry
        # pose. Identity is interpreted as an odometry reset in mapping mode.
        'Mem/IncrementalMemory': 'false' if recipe.mode == 'localization' or recipe.resume else 'true',
        'Mem/InitWMWithAllNodes': 'true',
        'pub_loc_pose_only_when_localizing': False,
        'initial_pose': '' if recipe.initial_pose is None else
            '{} {} 0 0 0 {}'.format(*recipe.initial_pose[:2], math.radians(recipe.initial_pose[2])),
    }
    conflicts = {k for k in contract if k in recipe.rtabmap and recipe.rtabmap[k] != contract[k]}
    if conflicts:
        raise ValueError(f'example owns these RTAB parameters: {sorted(conflicts)}')
    parameters.update(contract)
    return parameters


def database_info(path):
    path = Path(path).resolve(strict=True)
    with sqlite3.connect(path.as_uri() + '?mode=ro', uri=True) as connection:
        tables = {row[0] for row in connection.execute("SELECT name FROM sqlite_master WHERE type='table'")}
        if not {'Node', 'Data', 'Link'} <= tables:
            raise ValueError('database is not an RTAB-Map map')
        nodes = connection.execute('SELECT count(*) FROM Node WHERE id > 0').fetchone()[0]
        if not nodes:
            raise ValueError('RTAB-Map database contains no map nodes')
        return {'nodes': nodes, 'links': connection.execute('SELECT count(*) FROM Link').fetchone()[0],
                'max_node_id': connection.execute('SELECT max(id) FROM Node').fetchone()[0]}


def prepare_session(recipe):
    """Always create a new output; SQLite backup includes any committed WAL data."""
    if recipe.database:
        database_info(recipe.database)
    Path(recipe.output).mkdir(parents=True, exist_ok=True)
    directory = Path(tempfile.mkdtemp(dir=recipe.output,
        prefix=datetime.now().strftime('%Y%m%d-%H%M%S-') + recipe.mode + '-'))
    if recipe.database:
        with sqlite3.connect(Path(recipe.database).as_uri() + '?mode=ro', uri=True) as source:
            with sqlite3.connect(directory / 'rtabmap.db') as destination:
                source.backup(destination)
    (directory / 'recipe.json').write_text(json.dumps(asdict(recipe), indent=2) + '\n')
    return directory
