# Launch the whitelist bridge between this robot's DDS domain and the fleet's.
#
# robot_id is read from the system config INI at launch time (the workspace's
# convention) and is the node's namespace, in which the whitelist's local
# topics are resolved. Two parameter files, the later winning key by key: the
# factory params in this package, and the robot's own,
# config/params/<robot_id>/dds_bridge.yaml beside the INI -- its interface and
# the other robots' addresses, written by hand on the robot. With none the
# bridge starts, carries nothing and says why.
#
# No DDS environment is set here: the node chooses CycloneDDS and writes each
# domain's configuration itself (src/dds_bridge_node.cpp), so it cannot be
# started on the stack's own config by mistake.

import configparser
import os

import yaml

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch import logging as launch_logging
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

DEFAULT_SYSTEM_INI = os.path.expanduser("~/robot_ws/config/system.ini")
FALLBACK_ROBOT_ID = "default_robot"

logger = launch_logging.get_logger("dds_bridge.launch")


def read_robot_id(config_path: str) -> str:
    config = configparser.ConfigParser()
    if not config.read(config_path):
        logger.warning(
            f"System config '{config_path}' not found; "
            f"falling back to robot_id '{FALLBACK_ROBOT_ID}'"
        )
        return FALLBACK_ROBOT_ID

    robot_id = config.get("system", "robot_id", fallback="").strip()
    if not robot_id:
        logger.warning(
            f"No [system] robot_id in '{config_path}'; "
            f"falling back to '{FALLBACK_ROBOT_ID}'"
        )
        return FALLBACK_ROBOT_ID

    return robot_id


def robot_params(path: str):
    """Return the robot's own params file, or None.

    A file that does not parse is skipped with an error rather than handed to
    rcl, which aborts the process on a malformed params file.
    """
    if not os.path.isfile(path):
        logger.warning(
            f"No '{path}': the bridge has no interface and no peers, and carries nothing "
            "until that file sets them"
        )
        return None
    try:
        with open(path, encoding="utf-8") as f:
            if not isinstance(yaml.safe_load(f) or {}, dict):
                raise ValueError("top level is not a mapping")
    except (OSError, ValueError, yaml.YAMLError) as e:
        logger.error(f"'{path}' is unreadable ({e}); skipping it, factory params only")
        return None
    return path


def launch_setup(context, *args, **kwargs):
    config_path = LaunchConfiguration("system_config").perform(context)
    robot_id = read_robot_id(config_path)

    parameters = [LaunchConfiguration("params_file")]
    robot_path = LaunchConfiguration("robot_params_file").perform(context)
    if not robot_path:
        robot_path = os.path.join(
            os.path.dirname(config_path), "params", robot_id, "dds_bridge.yaml"
        )
    robot_file = robot_params(robot_path)
    if robot_file:
        parameters.append(robot_file)

    return [
        Node(
            package="syncai_dds_bridge",
            executable="dds_bridge_node",
            namespace=robot_id,
            output="screen",
            parameters=parameters,
        )
    ]


def generate_launch_description():
    default_params_file = os.path.join(
        get_package_share_directory("syncai_dds_bridge"), "params", "dds_bridge_params.yaml"
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "system_config",
                default_value=DEFAULT_SYSTEM_INI,
                description="System INI holding [system] robot_id",
            ),
            DeclareLaunchArgument(
                "params_file",
                default_value=default_params_file,
                description="Factory parameters",
            ),
            DeclareLaunchArgument(
                "robot_params_file",
                default_value="",
                description="The robot's own parameters; empty = "
                "config/params/<robot_id>/dds_bridge.yaml beside the INI",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
