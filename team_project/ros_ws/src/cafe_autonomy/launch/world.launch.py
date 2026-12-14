"""Start the shared Gazebo world and install its one-per-world contact system.

Start robots.launch.py only after CONTACT_SYSTEM_READY is printed and the
contact_loader child exits successfully.
"""
from pathlib import Path
import xml.etree.ElementTree as ET
import yaml

from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    cfg = Path(LaunchConfiguration('config').perform(context))
    config = yaml.safe_load(cfg.read_text())
    override = LaunchConfiguration('world_file').perform(context).strip()
    configured_world = override or config.get('world_file')
    world = Path(configured_world) if configured_world else (
        Path(share('serving_robot_gazebo')) / 'worlds' / 'cafe.world.sdf'
    )
    world_root = ET.parse(world).getroot().find('world')
    if world_root is None or world_root.get('name') != 'cafe':
        raise ValueError('TEAM Gazebo adapters require a world named cafe')

    args = '-r -v3 ' + str(world)
    if LaunchConfiguration('gui').perform(context) == 'false':
        args = '-s --headless-rendering ' + args

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(Path(share('ros_gz_sim')) / 'launch' / 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': args,
            'on_exit_shutdown': 'true',
        }.items(),
    )
    sim_clock = Node(
        package='cafe_autonomy_gazebo',
        executable='team_sim_clock',
        name='team_sim_clock',
    )
    loader = Node(
        package='cafe_autonomy',
        executable='contact_loader',
        name='contact_system_loader',
        output='screen',
    )

    def after_contact(event, _context):
        if event.returncode == 0:
            return [LogInfo(msg='World ready: contact_loader exited successfully')]
        return [
            LogInfo(msg='Contact system failed; world bringup is stopping'),
            EmitEvent(event=Shutdown(reason='Contact system unavailable')),
        ]

    return [
        gazebo,
        sim_clock,
        RegisterEventHandler(
            OnProcessExit(target_action=loader, on_exit=after_contact)
        ),
        loader,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('world_file', default_value=''),
        OpaqueFunction(function=setup),
    ])
