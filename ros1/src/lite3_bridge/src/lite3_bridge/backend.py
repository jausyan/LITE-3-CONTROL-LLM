"""What the API needs from the robot. RosBackend (ros_io.py) is the real one, FakeBackend (fake.py) runs without ROS."""


class Backend:
    def start(self):
        pass

    def state(self):
        """{'pose': {x,y,yaw}|None, 'pose_age': s, 'lidar_age': s, 'odom_age': s, 'goal': {...}, 'map_stamp': {...}}"""
        raise NotImplementedError

    def grid(self, kind):
        """kind 'slam' or 'static' -> encoded grid dict or None"""
        raise NotImplementedError

    def cloud(self, kind):
        """kind 'slam' (live 3D map) or 'static' (saved map) -> encoded cloud dict or None"""
        raise NotImplementedError

    def scan(self):
        """list of [x, y] in the map frame"""
        raise NotImplementedError

    def send_goal(self, x, y, yaw):
        raise NotImplementedError

    def cancel_goal(self):
        raise NotImplementedError

    def set_initial_pose(self, x, y, yaw):
        raise NotImplementedError

    def node_exists(self, name):
        """is a ROS node with this name registered (any owner)?"""
        raise NotImplementedError
