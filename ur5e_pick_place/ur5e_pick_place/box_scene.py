#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy

from moveit_msgs.msg import CollisionObject
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose


class BoxScene(Node):
    def __init__(self):
        super().__init__("box_scene")

        # Set up a publisher to the /collision_object topic with appropriate QoS settings
        # The QoS settings should ensure that the message is retained for late subscribers, 
        # which is important for MoveIt to receive the collision object information when it starts up.
        qos = QoSProfile(depth=1)
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL

        # Create a publisher for CollisionObject messages on the /collision_object topic
        self.pub = self.create_publisher(
            CollisionObject,
            "/collision_object",
            qos
        )

        self.get_logger().info("Waiting for MoveIt...")
        self.create_timer(1.0, self.publish_box)
        self.done = False

    def publish_box(self):
        if self.done:
            return

        box = CollisionObject()
        box.id = "table"

        # set your robot's base frame here
        box.header.frame_id = ... 


        primitive = SolidPrimitive()
        # set the primitive type and dimensions for the box
        primitive.type = ...
        primitive.dimensions = ...

        # set the pose of the box in the world frame
        pose = Pose()
        pose.position.x = ...
        pose.position.y = ...
        pose.position.z = ...
        pose.orientation.w = ...

        # add the primitive and pose to the collision object
        box.primitives.append(primitive)
        box.primitive_poses.append(pose)

        # add the box to the planning scene
        box.operation = CollisionObject.ADD

        # publish the collision object to the planning scene
        self.pub.publish(box)
        self.get_logger().info("Box published via /collision_object")

        self.done = True


def main():
    rclpy.init()
    node = BoxScene()
    rclpy.spin(node=node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
