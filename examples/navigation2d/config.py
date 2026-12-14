"""Example recipes; geometry and motion limits are explicit, never inferred."""
from dataclasses import dataclass, field
import math

from pyrobo import DWAConfig, DifferentialDrive, Footprint, NavigationConfig, SafetyConfig
from pyrobo.models.dynamics.config import DynamicsConfig
from pyrobo.planning import RRTConnectConfig, VoronoiConfig
from pyrobo.rsim.config import StackConfig
from rsim.drivers.configuration import (from_config, positive, source_reference, plain,
                                        mount_data, require_keys, absolute_name)


@dataclass(frozen=True)
class Recipe:
    footprint: dict
    sources: dict = field(default_factory=dict)
    map_frame: str = 'map_2d'
    odom_frame: str = 'odom_fused_icp'
    body_frame: str = 'base_footprint'
    scan_mount: dict = field(default_factory=lambda: dict(wrd_frame='base_footprint', ego_frame='laser_frame'))
    tf: dict = field(default_factory=lambda: dict(topic='/rsim/slam2d/tf', static_topic='/rsim/slam2d/tf_static'))
    actuator: dict = field(default_factory=lambda: dict(name='chassis', channel='navigation'))
    command_service: dict = field(default_factory=lambda: dict(name='navigation2d'))
    rviz: dict = field(default_factory=dict)
    planner: str = 'voronoi'
    planner_options: dict = field(default_factory=dict)
    dynamics: dict = field(default_factory=dict)
    controller: dict = field(default_factory=dict)
    track: float = .4
    max_linear: float = .05
    max_angular: float = .15
    max_distance: float | None = 2.  # None disables the optional radius from home.
    min_goal_distance: float = .6
    goal_clearance: float = .15  # Extra space beyond the full rotation radius.
    goal_tolerance: float = .10
    yaw_tolerance: float = .04
    control_period: float = .1
    execution_period: float = .05
    command_ttl: float = .2
    input_timeout: float = .3
    map_timeout: float | None = 2.  # None explicitly accepts a static, latched map.
    map_jump_distance: float = .25
    map_jump_angle: float = .25
    phase_timeout: float = 180.
    max_map_cells: int = 1_000_000
    max_obstacle_points: int = 20_000
    min_scan_fraction: float = .5
    motion_enabled: bool = False
    geometry_confirmed: bool = False
    schema_version: int = 1

    def __post_init__(self):
        if self.schema_version != 1 or type(self.schema_version) is not int:
            raise ValueError('unsupported schema_version')
        if self.planner not in ('voronoi', 'rrt'):
            raise ValueError('planner must be voronoi or rrt')
        body = Footprint(**self.footprint)
        for name in ('track', 'max_linear', 'max_angular', 'min_goal_distance',
                     'goal_clearance', 'goal_tolerance', 'yaw_tolerance', 'control_period',
                     'execution_period', 'command_ttl', 'input_timeout', 'phase_timeout',
                     'map_jump_distance', 'map_jump_angle'):
            positive(getattr(self, name), name)
        if self.map_timeout is not None:
            positive(self.map_timeout, 'map_timeout')
        if self.max_distance is not None:
            positive(self.max_distance, 'max_distance')
            if self.min_goal_distance+body.radius >= self.max_distance:
                raise ValueError('mission radius must fit the minimum goal distance and complete body')
        if not 0 < self.execution_period <= self.control_period <= self.command_ttl <= .3:
            raise ValueError('execution <= control <= command_ttl <= 0.3 required')
        for name in ('max_map_cells', 'max_obstacle_points'):
            positive(getattr(self, name), name, integer=True)
        if not math.isfinite(self.min_scan_fraction) or not 0 < self.min_scan_fraction <= 1:
            raise ValueError('min_scan_fraction must be in (0, 1]')
        for name in ('motion_enabled', 'geometry_confirmed'):
            if type(getattr(self, name)) is not bool:
                raise ValueError(name + ' must be boolean')
        if self.body_frame != 'base_footprint' or len({self.map_frame, self.odom_frame, self.body_frame}) != 3:
            raise ValueError('distinct map/odom/base_footprint frames are required')
        object.__setattr__(self, 'scan_mount', plain(mount_data(self.scan_mount, base=self.body_frame)))
        require_keys(self.sources, ('map', 'odom', 'scan', 'state', 'pose'), 'sources')
        sources = dict(self.sources)
        for key, kind, topic in (('map', 'grid', '/rsim/slam2d/map'),
                ('odom', 'odom', '/rsim/chassis_odometry_icp/filtered'),
                ('scan', 'scan', '/rsim/chassis/scan_raw'),
                ('state', 'state', '/rsim/chassis/diagnostics')):
            sources[key] = plain(source_reference(sources.get(key), kind=kind, default_topic=topic))
        if 'pose' in sources:
            sources['pose'] = plain(source_reference(sources['pose'], kind='pose'))
        object.__setattr__(self, 'sources', sources)
        require_keys(self.tf, ('topic', 'static_topic'), 'tf')
        for key in ('topic', 'static_topic'):
            absolute_name(self.tf[key], 'tf.'+key)
        require_keys(self.actuator, ('name', 'channel', 'transport'), 'actuator')
        if self.actuator.get('channel', 'navigation') != 'navigation':
            raise ValueError('navigation must use the navigation command channel')
        from rsim.runtime.service import topic_prefix
        topic_prefix(self.actuator.get('name', 'chassis'))
        require_keys(self.command_service, ('name', 'transport'), 'command_service')
        topic_prefix(self.command_service.get('name', 'navigation2d'))
        require_keys(self.rviz, ('enabled', 'goal_topic', 'point_topic', 'command_topic', 'path_topic',
            'trajectory_topic', 'status_topic', 'goal_action'), 'rviz')
        if type(self.rviz.get('enabled', False)) is not bool or self.rviz.get('goal_action', 'preview') not in ('preview', 'start'):
            raise ValueError('rviz.enabled must be boolean; goal_action must be preview or start')
        for key, value in self.rviz.items():
            if key.endswith('_topic'):
                absolute_name(value, 'rviz.'+key)
        self.stack()

    @classmethod
    def from_config(cls, path, overrides=None):
        return from_config(cls, path, section='navigation2d', overrides=overrides)

    def stack(self, *, cell_radius=0.):
        """Include the occupied cell's complete square in point collision tests."""
        body = Footprint(**self.footprint)
        from dataclasses import replace
        body = replace(body, margin=body.margin + cell_radius)
        model = DifferentialDrive(track=self.track, max_speed=self.max_linear,
            max_reverse_speed=self.max_linear, max_yaw_rate=self.max_angular,
            max_wheel_speed=self.max_linear + self.track*self.max_angular/2)
        dynamics = DynamicsConfig(**dict(drive_acceleration=.15, brake_acceleration=.15,
            yaw_acceleration=.4, linear_jerk=.5, yaw_jerk=1.) | self.dynamics)
        settings = dict(prediction_time=1., integration_dt=.1, linear_samples=3, angular_samples=7,
            lookahead=.5, goal_tolerance=self.goal_tolerance, yaw_tolerance=self.yaw_tolerance,
            min_turn_yaw_rate=min(.05, self.max_angular), allow_reverse=False,
            max_speed=self.max_linear, max_yaw_rate=self.max_angular)
        settings.update(self.controller)
        controller = DWAConfig(**settings)
        options = dict(time_budget=.15, clearance=.03, path_spacing=.1) | self.planner_options
        planner = (VoronoiConfig if self.planner == 'voronoi' else RRTConnectConfig)(**options)
        return StackConfig(model=model, footprint=body, dynamics=dynamics, controller=controller,
            planner=planner, adaptive_clearance=False, navigation=NavigationConfig(
                lookahead=controller.lookahead, goal_tolerance=self.goal_tolerance, yaw_tolerance=self.yaw_tolerance),
            safety=SafetyConfig(max_state_age=self.input_timeout, max_cloud_age=self.map_timeout or self.input_timeout),
            control_period=self.control_period, execution_period=self.execution_period,
            command_horizon=self.command_ttl, max_result_age=self.command_ttl,
            command_speed_limit=self.max_linear, command_yaw_limit=self.max_angular)
