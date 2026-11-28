"""Explore Node"""

import sys

from example_interfaces.msg import Int64
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_srvs.srv import Empty
from geometry_msgs.msg import Point 
from nav_msgs.msg import OccupancyGrid


#https://docs.ros.org/en/noetic/api/nav_msgs/html/msg/OccupancyGrid.html
class Explore(Node):
    """
    Explore Node.

    Publishes
    ---------
    goal_point (geometry_msgs/msg/Point.msg0 - the point in map the robot should move to next

    Subscribes
    ----------
    OccupancyGrid (nav_msgs/OccupancyGrid.msg) - grid of occupied cells on map

    """

    def __init__(self):
        """Create ExploreNode."""
        super().__init__('explore')
        self.get_logger().info('explore node')

        self._sub = self.create_subscription(OccupancyGrid, '/map', self.map_callback, 10)
        self._pub = self.create_publisher(Point, '/destination', 10)
    
    def map_callback(self, msg):
        """Map Callback"""
        self.resolution = msg.info.resolution
        self.width = msg.info.width 
        self.height = msg.info.height
        self.map_origin_x = msg.info.origin.position.x
        self.map_origin_y = msg.info.origin.position.y
        self.grid = msg.data

        # Extract data 
        

    def frontier(self,current_map):
        pass

        

def main(args=None):
    """Entrypoint for the explore node ROS node."""
    try:
        with rclpy.init(args=args):
            node = Explore()
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main(sys.argv)