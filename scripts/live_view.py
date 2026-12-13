"""Publish measurements for RViz without changing planner inputs."""

from geometry_msgs.msg import Point
from office_sensors import DisplayCloud
from visualization_msgs.msg import Marker


class View:
    def __init__(self, node):
        from sensor_msgs.msg import PointCloud2

        self.cloud = node.create_publisher(PointCloud2, "/explab/observed", 1)
        self.pub = node.create_publisher(Marker, "/explab/live", 10)
        self.path = []
        self.history = DisplayCloud()

    def update(self, odom, pts, target, origin):
        def marker(kind, label, color, size):
            m = Marker(header=odom.header, ns=label, type=kind)
            m.pose.orientation.w = 1.0
            m.scale.x, m.scale.y, m.scale.z = size
            m.color.r, m.color.g, m.color.b, m.color.a = color
            return m

        pose = odom.pose.pose
        arrow = marker(Marker.ARROW, "Aircraft", (1.0, 0.3, 0.1, 1.0), (1.2, 0.4, 0.4))
        arrow.pose = pose
        self.pub.publish(arrow)
        path = marker(
            Marker.LINE_STRIP, "Measured path", (1.0, 0.82, 0.2, 1.0), (0.10, 0.1, 0.1)
        )
        self.path.append(pose.position)
        path.points = self.path
        self.pub.publish(path)
        goal = marker(
            Marker.SPHERE, "Planner command", (1.0, 0.18, 0.65, 1.0), (0.48, 0.48, 0.48)
        )
        if target:
            goal.pose.position = Point(x=target[0], y=target[1], z=target[2])
        else:
            goal.action = Marker.DELETE
        self.pub.publish(goal)
        from sensor_msgs.msg import PointCloud2, PointField

        if len(self.path) % 3 == 1:
            arr = self.history.update(origin, pts)
            self.cloud.publish(
                PointCloud2(
                    header=odom.header,
                    height=1,
                    width=len(arr),
                    fields=[
                        PointField(name=k, offset=4 * j, datatype=7, count=1)
                        for j, k in enumerate("xyz")
                    ],
                    point_step=12,
                    row_step=12 * len(arr),
                    data=arr.tobytes(),
                    is_dense=True,
                )
            )
