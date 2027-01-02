"""Lance le nœud de dessin (la simulation et le nœud de contrôle doivent déjà tourner).

    ros2 launch five_bars_control draw.launch.py [drawing:=fichier.yaml]
        [max_spacing:=0.01] [interval:=1.0]
"""
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def create_node(context):
    share = Path(get_package_share_directory("five_bars_description"))
    config = yaml.safe_load((share / "config" / "geometry.yaml").read_text(encoding="utf-8"))
    parameters = {
        "geometry": config["geometry"],
        "limits": config["limits"],
        "drawing": LaunchConfiguration("drawing").perform(context),
    }
    # Un réglage n'est transmis que s'il est donné : sinon celui du fichier s'applique.
    for name in ("max_spacing", "interval"):
        value = LaunchConfiguration(name).perform(context)
        if value:
            parameters[name] = float(value)
    return [Node(
        package="five_bars_control",
        executable="five_bars_draw_node",
        output="screen",
        parameters=[parameters],
    )]


def generate_launch_description():
    drawings = Path(get_package_share_directory("five_bars_control")) / "drawings"
    return LaunchDescription([
        DeclareLaunchArgument(
            "drawing", default_value=str(drawings / "carre.yaml"),
            description="Fichier du dessin"),
        DeclareLaunchArgument(
            "max_spacing", default_value="",
            description="Espacement maximal entre deux points (m)"),
        DeclareLaunchArgument(
            "interval", default_value="",
            description="Temps entre deux points envoyés (s)"),
        OpaqueFunction(function=create_node),
    ])
