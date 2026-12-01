"""
Lance toute la simulation : Gazebo, le pont ROS <-> Gazebo, le programme de
suivi (3 noeuds) et la vue camera.

    ros2 launch suivi_aruco simulation.launch.py
    ros2 launch suivi_aruco simulation.launch.py mode_cible:=cercle
    ros2 launch suivi_aruco simulation.launch.py gui:=false vue:=false   (sans fenetre)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    paquet = get_package_share_directory("suivi_aruco")
    monde = os.path.join(paquet, "worlds", "suivi.sdf")
    parametres = os.path.join(paquet, "config", "parametres.yaml")
    pont = os.path.join(paquet, "config", "pont.yaml")

    gui = LaunchConfiguration("gui")
    vue = LaunchConfiguration("vue")
    mode_cible = LaunchConfiguration("mode_cible")

    # avec l'interface : "-r monde" ; sans : serveur seul, rendu camera sans ecran
    options_gz = PythonExpression(
        ["'-r ' if '", gui, "' == 'true' else '-r -s --headless-rendering '"])

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": [options_gz, monde], "on_exit_shutdown": "true"}.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true", description="fenetre Gazebo"),
        DeclareLaunchArgument("vue", default_value="true", description="image annotee (rqt)"),
        DeclareLaunchArgument("mode_cible", default_value="lateral",
                              description="immobile, avant_arriere, lateral, cercle"),

        # pour que Gazebo trouve model://robot et model://cible
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", os.path.join(paquet, "models")),

        gazebo,

        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            name="pont_gz",
            parameters=[{"config_file": pont, "use_sim_time": True}],
            output="screen",
        ),

        Node(
            package="suivi_aruco",
            executable="suivi_aruco",
            parameters=[parametres, {"mode": mode_cible}],
            output="screen",
        ),

        Node(
            package="rqt_image_view",
            executable="rqt_image_view",
            arguments=["/cible/image_debug"],
            condition=IfCondition(vue),
        ),
    ])
