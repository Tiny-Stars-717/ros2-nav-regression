"""Build a double aisle scene from installed Nav2 assets. Units: metres."""

from pathlib import Path
from xml.etree import ElementTree as ET
from ament_index_python.packages import get_package_share_directory
import yaml
import xacro
import numpy as np
from PIL import Image

tb = Path(get_package_share_directory("nav2_minimal_tb3_sim"))
nav = Path(get_package_share_directory("nav2_bringup"))
walls = [
    (0, 2, 6.2, 0.1),
    (0, -2, 6.2, 0.1),
    (3, 0, 0.1, 4),
    (-3, 0, 0.1, 4),
    (0, 0, 1.5, 0.90),
    (-2.83, 1.4, 0.22, 0.42),
    (2.7, -1.5, 0.5, 0.3),
]


def map_for(scenario):
    return "door" if scenario == "S2" else "aisle"


def scene(
    d,
    x=-1.8,
    y=0.88,
    yaw=0.0,
    radius=0.70,
    gui=False,
    tf_tolerance=1.4,
    legacy=False,
    scenario="S1",
):
    map_id = map_for(scenario)

    def parse(f):
        return ET.fromstring(
            xacro.process_file(
                str(tb / f), mappings={"headless": "false" if gui else "true"}
            ).toxml()
        )

    sdf = parse("worlds/tb3_sandbox.sdf.xacro")
    world = sdf.find("world")
    world.find("physics/real_time_factor").text = "1.6" if not gui else "1"
    world.remove(world.find("model[@name='turtlebot3_world']"))
    world.append(
        ET.fromstring(
            '<plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>'
        )
    )
    bitmap = np.full((100, 140), 254, dtype=np.uint8)
    layout = walls
    if scenario == "S2":
        # 1.00 m door between y=-.50 and y=.50, robot diameter .44 m.
        layout = walls[:4] + [(0, 1.25, 0.20, 1.5), (0, -1.25, 0.20, 1.5)] + walls[5:]
    for i, (a, b, w, h) in enumerate(layout):
        shape = f"<geometry><box><size>{w} {h} 0.8</size></box></geometry>"
        world.append(
            ET.fromstring(f"""<model name="rack{i}"><static>true</static><pose>{a} {b} 0.4 0 0 0</pose>
          <link name="frame"><collision name="barrier{i}">{shape}</collision>
          <visual name="panel">{shape}<material><ambient>0.15 0.45 0.75 1</ambient></material></visual></link></model>""")
        )
        bitmap[
            round(50 - 20 * (b + h / 2)) : round(50 - 20 * (b - h / 2)),
            round(70 + 20 * (a - w / 2)) : round(70 + 20 * (a + w / 2)),
        ] = 0
    Image.fromarray(bitmap).save(d / f"{map_id}.pgm")
    (d / f"{map_id}.yaml").write_text(
        yaml.safe_dump(
            dict(
                image=f"{map_id}.pgm",
                resolution=0.05,
                origin=[-3.5, -2.5, 0.0],
                occupied_thresh=0.65,
                free_thresh=0.19,
                negate=0,
                mode="trinary",
            )
        )
    )
    robot = parse("urdf/gz_waffle.sdf.xacro").find("model")
    robot.find("pose").text = f"{x} {y} 0.01 0 0 {yaw}"
    for link in robot.findall("link"):
        for sensor in link.findall("sensor"):
            if "camera" in link.attrib["name"]:
                link.remove(sensor)
    for uri in robot.iter("uri"):
        uri.text = uri.text.replace("package://nav2_minimal_tb3_sim", str(tb))
    contact_topics = []
    for link in robot.findall("link"):
        for c in link.findall("collision"):
            link.append(
                ET.fromstring(f"""<sensor name="bumper" type="contact">
            <always_on>true</always_on><contact><collision>{c.get("name")}</collision></contact></sensor>""")
            )
            contact_topics.append(
                f"/world/default/model/turtlebot3_waffle/link/{link.get('name')}/sensor/bumper/contact"
            )
    robot.append(
        ET.fromstring("""<plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
    <odom_frame>world</odom_frame><robot_base_frame>truth_base</robot_base_frame>
    <odom_publish_frequency>30</odom_publish_frequency><odom_topic>/truth</odom_topic>
    <tf_topic>/truth_tf</tf_topic></plugin>""")
    )
    if scenario == "S3":
        # Gravity-free box with a real collision body and an independent odometry topic.
        start_y = 1.75 if y > 0 else -1.75
        world.append(
            ET.fromstring(f"""
        <model name="cart"><pose>.30 {start_y} .30 0 0 0</pose>
          <link name="cart_link"><gravity>false</gravity>
            <inertial><mass>10</mass><inertia><ixx>.30</ixx><iyy>.30</iyy><izz>.10</izz></inertia></inertial>
            <collision name="barrier_cart"><geometry><box><size>.24 .24 .54</size></box></geometry></collision>
            <visual name="panel"><geometry><box><size>.24 .24 .54</size></box></geometry>
              <material><ambient>1 .3 .1 1</ambient></material></visual></link>
          <plugin filename="gz-sim-velocity-control-system" name="gz::sim::systems::VelocityControl"><topic>/cart/cmd_vel</topic></plugin>
          <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
            <odom_frame>world</odom_frame><robot_base_frame>cart_link</robot_base_frame>
            <odom_publish_frequency>30</odom_publish_frequency><odom_topic>/cart/odom</odom_topic>
            <tf_topic>/cart/truth_tf</tf_topic></plugin></model>""")
        )
    world.append(robot)
    ET.ElementTree(sdf).write(d / f"{map_id}.sdf")
    bridge = yaml.safe_load((tb / "configs/turtlebot3_waffle_bridge.yaml").read_text())
    for entry in bridge:
        if entry["topic_name"] == "scan":
            entry.pop("topic_name")
            entry.update(ros_topic_name="/scan_raw", gz_topic_name="/scan")
    for name, ros, gz in [
        ("truth", "nav_msgs/msg/Odometry", "Odometry"),
        ("bumper", "ros_gz_interfaces/msg/Contacts", "Contacts"),
    ]:
        bridge.append(
            dict(
                topic_name="/" + name,
                ros_type_name=ros,
                gz_type_name="gz.msgs." + gz,
                direction="GZ_TO_ROS",
            )
        )
    bumper = bridge.pop()
    bumper.pop("topic_name")
    for topic in contact_topics:
        bridge.append(dict(bumper, ros_topic_name="/bumper", gz_topic_name=topic))
    if scenario == "S3":
        bridge.extend(
            [
                dict(
                    topic_name="/cart/cmd_vel",
                    ros_type_name="geometry_msgs/msg/Twist",
                    gz_type_name="gz.msgs.Twist",
                    direction="ROS_TO_GZ",
                ),
                dict(
                    topic_name="/cart/odom",
                    ros_type_name="nav_msgs/msg/Odometry",
                    gz_type_name="gz.msgs.Odometry",
                    direction="GZ_TO_ROS",
                ),
            ]
        )
    (d / "bridge.yaml").write_text(yaml.safe_dump(bridge))
    cfg = yaml.safe_load((nav / "params/nav2_params.yaml").read_text())
    if tf_tolerance is not None:
        cfg["amcl"]["ros__parameters"]["transform_tolerance"] = float(tf_tolerance)
    cfg["amcl"]["ros__parameters"].update(
        set_initial_pose=True,
        initial_pose=dict(x=float(x), y=float(y), z=0.0, yaw=float(yaw)),
    )
    # Tighter internal stopping target leaves room for localization error.
    if not legacy:
        cfg["controller_server"]["ros__parameters"]["general_goal_checker"].update(
            xy_goal_tolerance=0.14, yaw_goal_tolerance=0.19
        )
    cfg["local_costmap"]["local_costmap"]["ros__parameters"]["inflation_layer"][
        "inflation_radius"
    ] = radius
    (d / "nav.yaml").write_text(yaml.safe_dump(cfg, sort_keys=False))


if __name__ == "__main__":
    scene(Path(".runtime"))
