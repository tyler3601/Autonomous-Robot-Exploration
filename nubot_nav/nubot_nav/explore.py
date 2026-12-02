"""Explore Node"""

import sys
import numpy as np
from collections import deque
import random
import math
from std_msgs.msg import ColorRGBA

from example_interfaces.msg import Int64
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_srvs.srv import Empty
from geometry_msgs.msg import Point 
from visualization_msgs.msg import Marker
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
import tf2_ros
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener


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
        self.frontier_pub = self.create_publisher(Marker, "/frontiers", 10)
        self.nav_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.get_logger().info("Publishers and subscribers initialized")
        # Keep track if we havae outstanding goal (False -> ready for new goal)
        self.navigating = False

        # The buffer stores received tf frames
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
    
    def map_callback(self, msg):
        """Map Callback"""
        self.resolution = msg.info.resolution
        self.width = msg.info.width 
        self.height = msg.info.height
        self.map_origin_x = msg.info.origin.position.x
        self.map_origin_y = msg.info.origin.position.y
        self.grid = msg.data

        # Extract data 
        # BEGIN_CITATION [1]
        map = np.array(self.grid).reshape(-1, self.width)
        # ENDCITATION 

        # Call Helper Functions
        frontier_cells = self.frontier(map)
        frontier_regions = self.group_frontiers(frontier_cells)
        centroids = self.find_centroids(frontier_regions)


        #GOAL
        if self.navigating == False:

            goal = self.closest_frontier_cells(frontier_regions, centroids,map)
            print("Selected goal:", goal)

            if goal is not None:
                goal_x,goal_y = goal

                # check if nav2 is ready
                if self.nav_client.server_is_ready():
                    self.navigating = True
                    self.send_goal(goal_x, goal_y)


        #Viusalize in Rviz
        self.publish_frontier_regions(frontier_regions, msg)

    # BEGIN_CITATION [6 ]
    def goal_response_callback(self, future):

        goal_handle = future.result()

        if not goal_handle.accepted:
            print("Goal rejected")
            self.navigating = False
            return
        print("Goal accepted")

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.result_callback)


    def result_callback(self, future):
        print("Navigation finished")
        self.navigating = False
    # END_CITATION

    def send_goal(self, x, y):
        # BEGIN_CITATION [5]
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = float(x)
        goal_msg.pose.pose.position.y = float(y)
        goal_msg.pose.pose.orientation.w = 1.0
        
        future = self.nav_client.send_goal_async(
        goal_msg, feedback_callback=self.feedback_callback)
        # END_CITATION

        # BEGIN_CITATION [6]
        future.add_done_callback(self.goal_response_callback)
        # END_CITATION
        
    def feedback_callback(self, feedback_msg):
        feedback = feedback_msg.feedback
        self.get_logger().info(f'Distance left: {feedback.distance_remaining}')

    def get_robot_position(self):
        """Retrieve robot poistion in map frame"""
        try:
            trans = self.buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())

            robot_x = trans.transform.translation.x
            robot_y = trans.transform.translation.y

            return robot_x, robot_y
        
        except tf2_ros.LookupException as e:
            # the frames don't exist yet
            self.get_logger().info(f'Lookup exception: {e}')
        except tf2_ros.ConnectivityException as e:
            # the tf tree has a disconnection
            self.get_logger().info(f'Connectivity exception: {e}')
        except tf2_ros.ExtrapolationException as e:
            # the times are two far apart to extrapolate
            self.get_logger().info(f'Extrapolation exception: {e}')

        return None

    def closest_frontier_cells(self, frontier_regions, centroids, map):
        """Find frontier cell closest to each centroid"""

        robot_position = self.get_robot_position()

        if robot_position == None:
            return None

        # first find closest region
        closest_centroid = None 
        smallest_distance = 100000
        largest_region = 0
        for i in range(len(centroids)):

            # add region size requirement
            if len(frontier_regions[i]) < 5:
                continue

            centroid = centroids[i]
            x,y = centroid

            # Convert grid coordinates to world coordinates
            world_x = self.map_origin_x + (x + 0.5) * self.resolution
            world_y = self.map_origin_y + (y + 0.5) * self.resolution

            dist = math.dist(robot_position, (world_x,world_y))

            #ignore centroids very close to robot
            if dist < 1.5:
                continue
            
            if len(frontier_regions[i]) > largest_region:
                largest_region = len(frontier_regions[i])
                closest_centroid = centroid
                closest_region = frontier_regions[i]

        # now check if that closest centroid is actually free
        if closest_centroid is None:
            return None
        
        x,y = closest_centroid
        x = round(x)
        y=round(y)
        if map[y][x] == 0:
            goal_x = self.map_origin_x + (x + 0.5) * self.resolution
            goal_y = self.map_origin_y + (y + 0.5) * self.resolution
            return goal_x, goal_y

        # if not, find closest cell that is free
        # check our frontier region of cells (pick closet)
        else:
            closest_distance = 1000000
            closest_cell = None

            for cell in closest_region:
                dist = math.dist(cell, closest_centroid)
                if dist < closest_distance:
                    closest_distance = dist
                    closest_cell = cell
            
            x,y = closest_cell
            goal_x = self.map_origin_x + (x + 0.5) * self.resolution
            goal_y = self.map_origin_y + (y + 0.5) * self.resolution
            return goal_x, goal_y



    def frontier(self,map):
        """Find frontier cells on map"""
        height, width = map.shape
        frontier_cells = []
        for row in range(1, height-1):
            for col in range(1, width-1):

                #is the cell free that
                if map[row][col] == 0:

                    #are the neighbors unknown
                    if (map[row-1][col] == -1 or

                        map[row+1][col] == -1 or

                        map[row][col-1]  == -1 or

                        map[row][col+1] == -1):

                        frontier_cells.append((col,row))

        return frontier_cells

    # BEGIN_CITATION [3]
    def group_frontiers(self, frontiers_cells):
        """Group our list of frontier cells into distinct regions"""
        # Convert our list of frontier cells into a set (makes lookup faster)
        remaining_frontier_set = set(frontiers_cells)

        # Save our regions
        regions = []

        while len(remaining_frontier_set) > 0:

            # first arbitrary cell to pick
            init_cell = remaining_frontier_set.pop()

            # Start building frontiers by removing one element from set
            curr_region = [init_cell]

            # Use deque for efficiency - stores cells that need to be checked 
            # and places into a region 
            queue = deque()
            # Add starting frontier cell to region 
            queue.append(init_cell)

            # keep checking cells as long as there are some left in queue
            while len(queue) > 0:
                # remove cell from queue and get its coordinates
                x,y = queue.popleft()

                # List of its 8 neighbors
                neighbors = [
                            (x + 1, y),
                            (x - 1, y),
                            (x, y + 1),
                            (x, y - 1),
                            (x + 1, y + 1),
                            (x + 1, y - 1),
                            (x - 1, y + 1),
                            (x - 1, y - 1)
                            ]
                for neighbor in  neighbors:
                    if neighbor in remaining_frontier_set:
                        #remove from remaining 
                        remaining_frontier_set.remove(neighbor)
                        #add to the current region
                        curr_region.append(neighbor)
                        # Add to the queue so we can check its neighbros next
                        queue.append(neighbor)

            regions.append(curr_region)    
        return regions     
    # END_CITATION  

    def find_centroids(self, frontier_regions):
        """Calculate the centroid of each frontier region - use to determine where to explore next"""

        centroids = []

        for region in frontier_regions:

            x_total = 0
            y_total = 0
            for x,y in region:
                x_total += x
                y_total += y

            center_x = x_total / len(region)
            center_y = y_total / len(region)
            centroids.append((center_x,center_y))

        return centroids

    # BEGIN_CITATION [2]
    def publish_frontier_cells(self, frontiers, msg):
        """Publish frontier regions for visualization in rviz"""
        marker = Marker()

        marker.header.frame_id = msg.header.frame_id
        marker.header.stamp = self.get_clock().now().to_msg()

        marker.ns = "frontiers"
        marker.id = 0
        marker.type = Marker.POINTS
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0

        # Point size
        marker.scale.x = 0.05
        marker.scale.y = 0.05

        # Red color
        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 0.0
        marker.color.a = 1.0
        resolution = msg.info.resolution
        origin = msg.info.origin

        for x, y in frontiers:

            point = Point()

            # Convert grid coordinates to world coordinates
            point.x = origin.position.x + (x + 0.5) * resolution
            point.y = origin.position.y + (y + 0.5) * resolution
            point.z = 0.05

            marker.points.append(point)

        self.frontier_pub.publish(marker)
        # END_CITATION 

    def publish_frontier_regions(self, frontier_regions, msg):
        """Publish frontier regions for visualization in rviz"""
        marker = Marker()

        marker.header.frame_id = msg.header.frame_id
        marker.header.stamp = self.get_clock().now().to_msg()

        marker.ns = "frontiers"
        marker.id = 0
        marker.type = Marker.POINTS
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0

        # Point size
        marker.scale.x = 0.05
        marker.scale.y = 0.05

        marker.color.a = 1.0
        resolution = msg.info.resolution
        origin = msg.info.origin

        for region in frontier_regions:

            # BEGIN_CITATION [4]
            # Random color for each region
            color = ColorRGBA()
            color.r = random.random()
            color.g = random.random()
            color.b = random.random()
            color.a = 1.0
            # END_CITATION 

            for x, y in region:

                point = Point()

                # Convert grid coordinates to world coordinates
                point.x = origin.position.x + (x + 0.5) * resolution
                point.y = origin.position.y + (y + 0.5) * resolution
                point.z = 0.05

                marker.points.append(point)
                marker.colors.append(color)

        self.frontier_pub.publish(marker)
        

def main(args=None):
    """Entrypoint for the explore node ROS node."""
    try:
        with rclpy.init(args=args):
            node = Explore()

            #test
            #node.send_goal(2.0, 1.0)

            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main(sys.argv)