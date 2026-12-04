from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def stop_on_failure(event, context):
    if event.returncode and not context.is_shutdown:
        return [Shutdown(reason=f'{event.process_name} exited with code {event.returncode}')]
    return []


def configure(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    share = Path(get_package_share_directory('tron2_monitor'))
    qos = str(share / 'config/bag_qos.yaml')
    topics = ['/r1/joint_states', '/r1/imu', '/tf', '/tf_static', '/r1/robot_description', '/r1/run_info']
    mode, bag = arg('source'), arg('bag')
    topics.append('/diagnostics')
    if mode == 'replay':
        if not Path(bag, 'metadata.yaml').is_file():
            raise ValueError('Set bag to a completed MCAP bag directory')
        nodes = [ExecuteProcess(cmd=['ros2', 'bag', 'play', bag, '--storage', 'mcap',
                                     '--clock', '--delay', '2', '--qos-profile-overrides-path',
                                     qos, '--topics', *topics], output='screen')]
    else:
        urdf = (share / 'tron2a/SFYG_TRON2A/urdf/robot.urdf').read_text().replace(
            'package://robot_description/', 'package://tron2_monitor/')
        nodes = [Node(package='robot_state_publisher', executable='robot_state_publisher',
                      namespace='r1', parameters=[{'robot_description': ParameterValue(urdf, value_type=str),
                                                   'frame_prefix': 'r1/'}], on_exit=stop_on_failure)]
        params = {key: ParameterValue(arg(key), value_type=str) for key in
                  ('source', 'robot_ip', 'mapping', 'joint_topic', 'imu_topic', 'arm_topic', 'notes')}
        nodes.append(Node(package='tron2_monitor', executable='source_node.py', namespace='r1',
                          parameters=[params], on_exit=stop_on_failure, output='screen'))
        nodes.append(Node(package='tron2_monitor', executable='telemetry_health.py', namespace='r1',
                          parameters=[arg('health_config')], on_exit=stop_on_failure, output='screen'))
        if bag:
            if Path(bag).exists():
                raise ValueError(f'Choose a new recording directory: {bag}')
            nodes.append(ExecuteProcess(cmd=['ros2', 'bag', 'record', '-s', 'mcap', '-o', bag,
                                             '-b', '2147483648', '--qos-profile-overrides-path', qos, *topics],
                                        on_exit=stop_on_failure, output='screen'))
    nodes.append(Node(package='diagnostic_aggregator', executable='aggregator_node',
                      parameters=[str(share / 'config/analyzers.yaml'), {'use_sim_time': mode == 'replay'}],
                      condition=IfCondition(LaunchConfiguration('aggregate'))))
    nodes.append(Node(package='rviz2', executable='rviz2', arguments=['-d', str(share / 'config/monitor.rviz')],
                      parameters=[{'use_sim_time': mode == 'replay'}],
                      condition=IfCondition(LaunchConfiguration('rviz'))))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('source', default_value='demo', choices=['demo', 'sdk', 'bridge', 'replay']),
        DeclareLaunchArgument('health_config', default_value=str(
            Path(get_package_share_directory('tron2_monitor')) / 'config/sfyg.yaml')),
        DeclareLaunchArgument('aggregate', default_value='false'),
        DeclareLaunchArgument('robot_ip', default_value=''),
        DeclareLaunchArgument('mapping', default_value=''),
        DeclareLaunchArgument('joint_topic', default_value='/joint_states'),
        DeclareLaunchArgument('imu_topic', default_value='/imu/data'),
        DeclareLaunchArgument('arm_topic', default_value=''),
        DeclareLaunchArgument('notes', default_value=''),
        DeclareLaunchArgument('bag', default_value=''),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=configure),
    ])
