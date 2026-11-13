"""Three example modes assembled from the same local source Signals."""
from pathlib import Path

from rsim.core import Component
from rsim.core.signal import as_signal
from rsim.drivers.configuration import connect_source, shared_ros_context
from rsim.drivers.scan_odometry import ScanOdometryFactory
from rsim.drivers.odometry import OdometryFactory
from rsim.adapters.ros2.driver import Driver
from rsim.components.scan_filter import AngularScanMask

from .config import backend_parameters, database_info
from .native import NativeBoundary


def build(recipe, directory, *, sources=None, ros=None):
    """Construct only. Use prepare_session() before Runtime for saved-map modes.

    Inject wheel/scan/imu Signals to reuse an existing application graph, or
    leave them unspecified to connect the recipe's ROS/shared sources once.
    No control service or physical device driver is created.
    """
    injected = dict(sources or {})
    if set(injected) - {'wheel', 'scan', 'imu', 'odom'}:
        raise ValueError('unknown injected source')
    ros = shared_ros_context(ros, *injected.values())
    connected = {}
    inputs = ([('wheel', 'odom'), ('scan', 'scan')] +
              ([('imu', 'imu')] if recipe.estimator == 'fused' else [])
              if recipe.mode == 'odometry' else [('odom', 'odom'), ('scan', 'scan')])
    for name, kind in inputs:
        connected[name] = (as_signal(injected[name]) if name in injected else
                          connect_source(recipe.sources[name], kind=kind, ros=ros))
        if connected[name].clock != 'ros:system':
            raise ValueError('2D native estimators require ros:system sources')
    scan = connected['scan']
    if recipe.angle_masks:
        scan = AngularScanMask(scan, angle_masks=recipe.angle_masks).scan
    directory = Path(directory)
    icp = fusion = None
    odometry = connected.get('odom')
    if recipe.mode == 'odometry':
        icp = ScanOdometryFactory(mount=recipe.scan_mount, prefix=recipe.prefix,
            odom_frame=recipe.odom_frame, directory=str(directory), parameters=recipe.icp).build(
                ros=ros, wheel=connected['wheel'], scan=scan)
        odometry = icp.odometry
    if recipe.mode == 'odometry' and recipe.estimator == 'fused':
        fusion = OdometryFactory(imu_mount=recipe.imu_mount, directory=str(directory),
            prefix=recipe.prefix + '/fusion', world_frame=recipe.odom_frame,
            imu_options=recipe.imu_options, parameters=recipe.fusion,
            input_timeout=recipe.input_timeout).build(
                wheel=connected['wheel'], imu=connected['imu'], scan=icp, ros=ros)
        odometry = fusion.odometry
    backend = None
    saved_node_max = 0
    # Native inputs go straight to RTAB. Only non-ROS or modified Signals
    # need encoding at the algorithm boundary.
    direct = {name: recipe.sources[name]['topic'] for name in ('scan', 'odom')
              if recipe.mode != 'odometry' and name not in injected
              and recipe.sources[name]['kind'] == 'ros_topic'
              and not (name == 'scan' and recipe.angle_masks)}
    if recipe.mode != 'odometry':
        database = directory / 'rtabmap.db'
        if recipe.database:
            if database.resolve() == Path(recipe.database).resolve():
                raise ValueError('prepare a session copy before loading a saved map')
            if not database.is_file():
                raise ValueError('prepare_session must copy the saved database before build')
            saved_node_max = database_info(database)['max_node_id']
        elif database.exists():
            raise FileExistsError('new mapping requires a fresh session; use prepare_session')
        backend = Driver('rtabmap_slam', 'rtabmap',
            key='example-slam2d-db:' + str(database.resolve()),
            generated_parameters=backend_parameters(recipe, database),
            log_path=directory / 'rtabmap.log',
            remappings={'__ns': recipe.prefix, '__node': 'rtabmap', '/tf': recipe.tf['topic'],
                        '/tf_static': recipe.tf['static_topic'],
                        'scan': direct.get('scan', recipe.prefix+'/scan'),
                        'odom': direct.get('odom', recipe.prefix+'/odom')})
    boundary = NativeBoundary(scan, odometry, ros=ros, recipe=recipe, backend=backend,
                              saved_node_max=saved_node_max, direct=direct)
    from .commands import SlamCommands
    graph = SlamCommands(boundary, directory)
    ports = dict(scan=scan, odometry=odometry,
            pose=boundary.pose, grid=boundary.grid, map_pose=boundary.map_pose,
            map_to_odom=boundary.map_to_odom, status=boundary.status)
    if icp is not None:
        ports['icp_odometry'] = icp.odometry
    for name, signal in ports.items():
        graph.expose(name, signal)
    graph.sources, graph.icp, graph.fusion = connected, icp, fusion
    graph.backend, graph.boundary = backend, boundary
    return graph
