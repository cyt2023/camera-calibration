from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
import os
import sys
from ament_index_python.packages import get_package_share_directory

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from camera_correction import DEFAULT_CORRECTION_FILE, corrected_robot_description  # noqa: E402


def _robot_state_publisher(context):
    urdf_dir = os.path.join(get_package_share_directory('lwm_tf'), 'urdf')
    urdf_file = os.path.join(urdf_dir, 'T1_23dof_full_hal.urdf')
    with open(urdf_file, 'r') as infp:
        robot_description = infp.read()

    sim_robot_id = LaunchConfiguration('sim_robot_id')
    actions = []

    # Per-robot camera mount correction written by `ros2 run lwm_tf camera_calibration`.
    # Real robot only: a simulated camera matches the URDF exactly. A bad file never stops the launch.
    if sim_robot_id.perform(context) == '0':
        correction_file = LaunchConfiguration('camera_correction_file').perform(context)
        robot_description, level, message = corrected_robot_description(robot_description, correction_file)
        actions.append(LogInfo(msg=('lwm_tf: ' if level == 'info' else '[ERROR] lwm_tf: ') + message))

    # Empty prefix when sim_robot_id == '0' (real-robot / default case),
    # otherwise 'robot<N>/'
    robot_frame_prefix = PythonExpression([
        "'' if '", sim_robot_id, "' == '0' else 'robot' + '", sim_robot_id, "' + '/'"
    ])

    actions.append(Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='lwm_robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'frame_prefix': robot_frame_prefix,
            'publish_frequency': 100.0
        }],
        remappings=[
            ('joint_states', 'HAL/joint_states')
        ]
    ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'sim_robot_id',
            default_value='0',
            description='Robot ID to be used in simulation. When deploying on robot, use default value / do not set',
        ),
        DeclareLaunchArgument(
            'camera_correction_file',
            default_value=DEFAULT_CORRECTION_FILE,
            description="Per-robot camera mount correction from the camera calibration; ignored if missing "
                        "or invalid, 'none' switches it off",
        ),
        OpaqueFunction(function=_robot_state_publisher),
    ])
