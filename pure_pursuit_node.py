#!/usr/bin/env python3
# Robert Bergbaum, Artur Poole
# Pure pursuit algorithm. April 12th, 2024
# Implements pure pursuit of waypoints by getting waypoints within a certain distance and within the cars turning range. 


import rclpy
from rclpy.node import Node
import csv
from nav_msgs.msg import Odometry


import numpy as np
from sensor_msgs.msg import LaserScan
from ackermann_msgs.msg import AckermannDriveStamped, AckermannDrive
# TODO CHECK: include needed ROS msg type headers and libraries


from tf_transformations import euler_from_quaternion
from geometry_msgs.msg import Quaternion

WHEELBASE_SIM = 0.4
WHEELBASE_CAR = 0.25
WHEELBASE = WHEELBASE_SIM

RANGE_MIN = -2.35619449615
RANGE_MAX =  2.35619449615
STEP_AMMOUNT = (RANGE_MAX - RANGE_MIN) / 1080
CAR_WIDTH = 0.7
LOOK_AHEAD = 1.75
LOOK_AHEAD_DISTANCE = [LOOK_AHEAD - 0.1, LOOK_AHEAD + 0.1]

class PurePursuit(Node):
    """ 
    Implement Pure Pursuit on the car
    """
    def __init__(self):
        super().__init__('pure_pursuit_node')
        #Topics and subscribers
        lidarscan_topic = '/scan'
        drive_topic = '/drive'
        self.subscription = self.create_subscription(Odometry,'ego_racecar/odom',self.pose_callback,10)
        

        self.drive_pub = self.create_publisher(AckermannDriveStamped, "/drive", 10)
        self.waypoint_data = []
        with open("/home/ubuntu-z9/sim_ws/waypoints/race2.csv", 'r') as file:
            csvreader = csv.reader(file, delimiter=':')
            val = 0
            skip = 0
            for row in csvreader:
                rowData = row[0]
                #if (val % 10 == 0 ):

                result = [x.strip() for x in rowData.split(',')]
                self.waypoint_data.append([float(result[0]), float(result[1])]) # x, y, euler, speed, in map frame.
                #val = val + 1
                   
    def pose_callback(self, msg):
        # Car position and then orientation
        car_x = msg.pose.pose.position.x
        car_y = msg.pose.pose.position.y
        orientation_list = [msg.pose.pose.orientation.x,
                            msg.pose.pose.orientation.y,
                            msg.pose.pose.orientation.z,
                            msg.pose.pose.orientation.w]

        # Calculate car's orientation, yaw
        car_orientation = np.arctan2(2.0 * (orientation_list[3] * orientation_list[2] + orientation_list[0] * orientation_list[1]),
                                      1.0 - 2.0 * (orientation_list[1] ** 2 + orientation_list[2] ** 2))

        # Find the closest waypoint in front of the car
        closest_waypoint = None
        min_distance = float('inf')
        counter = 0
        for waypoint in self.waypoint_data:
            counter = counter + 1
            distance = ((car_x - waypoint[0]) ** 2 + (car_y - waypoint[1]) ** 2) ** 0.5
            if distance < min_distance and distance > LOOK_AHEAD:
                # Calculate angle between car's orientation and direction towards the waypoint
                waypoint_orientation = np.arctan2(waypoint[1] - car_y, waypoint[0] - car_x)
                angle_diff = np.abs(car_orientation - waypoint_orientation)

                angle_diff = min(angle_diff, 2 * np.pi - angle_diff)  # Ensure angle difference is within 180 range

                # Check if waypoint is behind the car (angle close to 90 degrees)
                angle_threshold = np.pi / 3  # 90 degrees in radians

                orientation_error = waypoint_orientation - car_orientation
                if (abs(orientation_error) > 2.0): # Orientation Error: occurs where car will suddendly steer into wall, but when set too high will break pursuit along 2nd straight with obstacles. 
                    # print("orientation_error is too big skipping this")
                    continue
                if angle_diff > angle_threshold:
                    # Waypoint is behind the car, ignore it
                    continue
                # Update closest waypoint
                closest_waypoint = waypoint
                min_distance = distance

        if closest_waypoint is not None:
            # Calculate orientation error towards the closest waypoint
            waypoint_orientation = np.arctan2(closest_waypoint[1] - car_y, closest_waypoint[0] - car_x)
            orientation_error = waypoint_orientation - car_orientation
            print("orientation_error ", orientation_error)

            # Calculate steering angle
            max_steering_angle = np.deg2rad(24)  # Maximum steering of 24

            # Calculate perpendicular distance from the waypoint to the line passing through the car's position
            # and oriented in the direction of the car's orientation
            waypoint_to_car_vector = np.array([car_x - closest_waypoint[0], car_y - closest_waypoint[1]])
            perpendicular_distance = np.linalg.norm(waypoint_to_car_vector) * np.sin(orientation_error)

            r = min_distance ** 2 / (2 * abs(perpendicular_distance))

            curvature = 1 / r
            steering_angle = np.arctan(WHEELBASE * curvature)

            steering_angle = np.clip(0.5 * orientation_error, -max_steering_angle, max_steering_angle) # clips the max steering angle just incase.

            # Velocity function & params -- temporary step function, able to traverse race2track in 9.6 seconds
            MAX_VELOCITY = 12
            MIN_VELOCITY = 0.05
            slope = 0.75
            if steering_angle < np.deg2rad(2):
                velocity = 8
            elif steering_angle < np.deg2rad(4):
                velocity = 6
            elif steering_angle < np.deg2rad(6):
                velocity = 4
            elif steering_angle < np.deg2rad(10):
                velocity = 2
            elif steering_angle < np.deg2rad(20):
                velocity = 1
            else:
                velocity = 0.5
            # velocity = MAX_VELOCITY - (MAX_VELOCITY - MIN_VELOCITY) / (1 + np.exp(slope * (abs(steering_angle) - 0.41)))


            # print("Car (x,y): ", car_x, " ", car_y)
            # print("closest_waypoint ", closest_waypoint) 
            # print("min_distance ", min_distance)
            # print("Index of waypoint: ", counter) 
            # print("angle (degrees): ", steering_angle * 180/np.pi)
            # print("Velocity: ", velocity)
            
            stopCar = False
            if stopCar:
                drive_msg = AckermannDriveStamped()
                drive_msg.drive.steering_angle = 0.0
                drive_msg.drive.speed = 0.0
                self.drive_pub.publish(drive_msg)
            else:
                drive_msg = AckermannDriveStamped()
                drive_msg.drive.steering_angle = steering_angle
                drive_msg.drive.speed = float(velocity)
                self.drive_pub.publish(drive_msg)
        else:
            print("No valid waypoint found in front of the car.")

        

def main(args=None):
    rclpy.init(args=args)
    print("PurePursuit Initialized")
    pure_pursuit_node = PurePursuit()
    rclpy.spin(pure_pursuit_node)

    pure_pursuit_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()