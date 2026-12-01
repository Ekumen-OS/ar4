from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue
from launch_ros.parameter_descriptions import ParameterFile
from launch_ros.substitutions import FindPackageShare

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution


def generate_launch_description():
    serial_port = LaunchConfiguration("serial_port")
    calibrate = LaunchConfiguration("calibrate")
    include_gripper = LaunchConfiguration("include_gripper")
    arduino_serial_port = LaunchConfiguration("arduino_serial_port")
    ar_model_config = LaunchConfiguration("ar_model")

    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution(
                [FindPackageShare("ar4_hardware_interface"), "urdf", "ar4.urdf.xacro"]
            ),
            " ",
            "ar_model:=",
            ar_model_config,
            " ",
            "serial_port:=",
            serial_port,
            " ",
            "calibrate:=",
            calibrate,
            " ",
            "arduino_serial_port:=",
            arduino_serial_port,
            " ",
            "include_gripper:=",
            include_gripper,
        ]
    )
    robot_description = {
        "robot_description": ParameterValue(robot_description_content, value_type=str)
    }

    joint_controllers_cfg = PathJoinSubstitution(
        [FindPackageShare("ar4_moveit_config"), "config", "ros2_controllers.yaml"]
    )

    # Since Jazzy the controller manager reads the robot description from the topic published by
    # robot_state_publisher instead of a parameter.
    controller_manager_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[
            ParameterFile(joint_controllers_cfg, allow_substs=True),
        ],
        remappings=[("~/robot_description", "/robot_description")],
        output="screen",
    )

    spawn_joint_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "arm_controller",
            "-c",
            "/controller_manager",
            "--controller-manager-timeout",
            "60",
        ],
        output="screen",
    )

    # Loaded inactive: it claims the same joints as arm_controller. Switch to it to stream joint
    # positions (teleoperation, learned policies) on /forward_position_controller/commands.
    spawn_forward_position_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "forward_position_controller",
            "--inactive",
            "-c",
            "/controller_manager",
            "--controller-manager-timeout",
            "60",
        ],
        output="screen",
    )

    gripper_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "gripper_controller",
            "-c",
            "/controller_manager",
            "--controller-manager-timeout",
            "60",
        ],
        output="screen",
        condition=IfCondition(include_gripper),
    )

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
        parameters=[robot_description],
    )

    joint_state_broadcaster = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "-c",
            "/controller_manager",
            "--controller-manager-timeout",
            "60",
        ],
        output="screen",
    )

    ld = LaunchDescription()
    ld.add_action(
        DeclareLaunchArgument(
            "serial_port",
            default_value="/dev/ttyACM0",
            description="Serial port to connect to the robot",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "calibrate",
            default_value="True",
            description="Calibrate the robot on startup",
            choices=["True", "False"],
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "include_gripper",
            default_value="True",
            description="Load the servo gripper hardware (Arduino Nano on arduino_serial_port). "
            "The robot description and the MoveIt config always include the gripper.",
            choices=["True", "False"],
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "arduino_serial_port",
            default_value="/dev/ttyUSB0",
            description="Serial port of the Arduino nano for the servo gripper",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "ar_model", default_value="ar4", choices=["ar4"], description="Model of AR4"
        )
    )
    ld.add_action(controller_manager_node)
    ld.add_action(spawn_joint_controller)
    ld.add_action(spawn_forward_position_controller)
    ld.add_action(gripper_controller_spawner)
    ld.add_action(robot_state_publisher_node)
    ld.add_action(joint_state_broadcaster)
    return ld
