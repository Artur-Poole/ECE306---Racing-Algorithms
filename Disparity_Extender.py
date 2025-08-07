
# Disparity Extender - March 28th, 2024
# Robert Bergbaum, Artur Poole

import rclpy
from rclpy.node import Node

import numpy as np
from sensor_msgs.msg import LaserScan
from ackermann_msgs.msg import AckermannDriveStamped, AckermannDrive
import math

GROUP_SIZE = 3
REJECT_VALUE = 3; # Setting max value to 4, any value outside should be removed. 

RANGE_MIN = -2.35619449615 # Simulation values for the lidar node. 
RANGE_MAX =  2.35619449615
STEP_AMMOUNT = (RANGE_MAX - RANGE_MIN) / 1080
CAR_WIDTH = 0.6 # car width is about 0.5 allows for a little natural tolerance



class ReactiveFollowGap(Node):
    def __init__(self):
        super().__init__('reactive_node')
        # Topics & Subs, Pubs
        lidarscan_topic = '/scan'
        drive_topic = '/drive'
        

        # TODO: Subscribe to LIDAR
        self.scan_sub = self.create_subscription(LaserScan, "/scan", self.lidar_callback, 10)
        
        # TODO: Publish to drive
        self.drive_pub = self.create_publisher(AckermannDriveStamped, "/drive", 10)

    # Returns the angle in radians of the given index based off the max and min angle. 
    def getAngleFromIndex(self, index):
        return (index - int(1080/2)) * STEP_AMMOUNT

    # Returns 0, edits to velocity curve in addition to increased car width allows car to make it around
    # Tolerance is as described in the UNC Disparity extender, to be a function of distance however we were unsusceful in getting an algorithm to work for this. 
    def getTolerance(self, distance):
        return 0
        # For straight at start, having hgih tolerance is needed to get it not to hit wall
        # At beggining of straight tolerance = 5
        # right at the corner set it 2.5, works better doesn't aim to far left or to far right

        # print("distance, ", distance)
        TOLERANCE_MAX = 8
        TOLERANCE_MIN = 0.5
        
        tolerance = 6 / (distance + 0.75) # Tolerances to high around small objects -- perfect for corners 
        # tolerance = (14 / (distance + 1.75)) - 2 # DOESN"T WORK PROPERLY
        if tolerance < TOLERANCE_MIN:
            tolerance = TOLERANCE_MIN
        if tolerance > TOLERANCE_MAX:
            tolerance = TOLERANCE_MAX



        print("tolerance", tolerance)
        return tolerance # CHANGE THIS LATER

        # return 1 # see if this is better for straights
        # # change to dynamically change on distance
        # valToReturn = 5
        # if distance < 1:
        #     valToReturn =  8
        # elif distance < 2:
        #     valToReturn = 4
        # elif distance < 3:
        #     valToReturn = 1
        # else:
        #     valToReturn = 0
        # print("Tolerance: ", valToReturn)
        # return valToReturn


    def preprocess_lidar(self, non_processed_ranges):
        """ Preprocess the LiDAR scan array. Expert implementation includes:
            1.Setting each value to the mean over some window
            2.Rejecting high values (eg. > 3m)
        """
        
        ranges = non_processed_ranges
        for i in range(0, 270): # Blind the car to back left and right -- removes 2/6 of edge view, might need to reduce
            ranges[i] = 0
            ranges[len(ranges) - 1 - i] = 0 
        threshold = 0.75 # Used 0.07 in my previous wall gap, Online reccomends 0.1 or 0.2

        MAX_VALUE = 4 # Not supposed to be used, if tolerance function worked properly or distance between points, then this would not be required. Sets max distance in ranges, decreases likelyhood of collision and severly cripples car speed and perception.
        for i in range(len(ranges)):
            if (ranges[i] > 4):
                ranges[i] = 4        

        disparities = np.zeros(len(ranges))

        disparity_count = 0
        for i in range(271, len(ranges) - 270 - 1): # For loop that exclused blinded lidar range, and checks for disparities. 
            if abs(ranges[i] - ranges[i-1]) > threshold:
                disparities[i-1] = 1
                disparity_count = disparity_count + 1


        # Core of disparity extender algorithm.
        # go through valid points in lidar scan and check if theirs a disparity.
        # If so: Get the closestPoint and farthestPoint from the points adjacent to the disparity
        # Determine in which direction to extend the disparity --> Our index range is backwards: 
        # Right of car is ranges 0-540, and left is 540-1080. We distinguish this by saying extend left in index and right meaning right in the physical world, but left in the index

        for i in range(270+2, len(disparities) - 270 - 2):
            if i - 1 > 0 and i + 1 < len(disparities): # If within bounds we check adjactent points to disparity
                if (disparities[i] == 1):
                    rightDistance = ranges[i-1]
                    leftDistance = ranges[i+1] # Left in variable will refer to the physical left but in the index its positive or to the right.
                    extendToLeft = False 

                    number_of_lidar_samples = 0

                    if rightDistance > leftDistance: # Determine direction to extend. 
                        extendToLeft = True 

                    if extendToLeft: # traverse right or negatively in index
                        alpha = self.getAngleFromIndex(i-1)
                        i1 = i - 1
                        d1 = rightDistance
                        for j in range(i1+1, 270, -1):
                            # print("j1: ", j)
                            # print("Angle from i1: ", self.getAngleFromIndex(i1), " Angle j: ", self.getAngleFromIndex(j) )
                            alpha = self.getAngleFromIndex(i1)
                            beta = self.getAngleFromIndex(j)
                            if (alpha == beta):
                                continue

                            d =  math.sqrt(2 * d1**2 - 2 * d1**2 * math.cos(alpha - beta)) # Gets the length from both points on unit circle of radius d1 or shorterRadius. Gets direction distance not arc
                            if (d > (CAR_WIDTH/2) + self.getTolerance(ranges[i1])):
                                number_of_lidar_samples = i1 - j
                                # print("scuess 1, number_of_lidar_samples: ", number_of_lidar_samples)
                                break   
                            
                        if number_of_lidar_samples > 0:
                            for j in range(i1+1, i1 - number_of_lidar_samples, -1): # traverse to the left in index or right on screen and set points to d1
                                # if disparities[j-1] == 1:
                                #     print("1. Ending at ", i-1, " disparity")
                                #     break
                                if (ranges[j] > leftDistance):
                                    ranges[j] = leftDistance

                        # print("traverse right or negatively in index, lidarSamples ", number_of_lidar_samples, "Extending from ", i1, " -> ", (i1 - number_of_lidar_samples), ", Low value: ", leftDistance, ", High value: ", rightDistance )
                    else: # Traverse left or to positively in index
                        # print("Starting the tarverse left or positive")
                        alpha = self.getAngleFromIndex(i+1)
                        i1 = i + 1
                        d1 = leftDistance

                        for j in range(i1-1, len(ranges) - 270, 1):
                            alpha = self.getAngleFromIndex(i1)
                            beta = self.getAngleFromIndex(j)
                            if (alpha == beta):
                                continue
                            d =  math.sqrt(2 * d1**2 - 2 * d1**2 * math.cos(beta - alpha))
                            # print("Distance d: ", d)
                            if (d > (CAR_WIDTH/2) + self.getTolerance(ranges[i1])):
                                number_of_lidar_samples = j - i1
                                # print("scuess 2, number_of_lidar_samples: ", number_of_lidar_samples)
                                break
                        if number_of_lidar_samples > 0:
                            for j in range(i1-1, i1 + number_of_lidar_samples, 1): # traverse to the left in index or right on screen and set points to d1
                                # if disparities[j+1] == 1: # TRYING TO STOP OVERWRITE OF OTHER DISPARITIES
                                #     print("2. Ending at: ", i+1, " disparity")
                                #     break
                                if (ranges[j] > rightDistance):
                                    ranges[j] = rightDistance




        # print(ranges) # Final Ranges, edited for disparities
        return ranges

    def lidar_callback(self, data):

        """ Process each LiDAR scan as per the Follow Gap algorithm & publish an AckermannDriveStamped Message
        """


        ranges = data.ranges

        new_ranges = self.preprocess_lidar(ranges)

        farthestPoint = [0, 0.2]
        for i in range(270, len(new_ranges) - 270):
            if new_ranges[i] > farthestPoint[1]:
                farthestPoint = [i, new_ranges[i]]


        angle = self.getAngleFromIndex(farthestPoint[0])


        frontRange = ranges[540]
        velocity = 0.25
        MAX_SPEED = 7.0
        MIN_SPEED = 0.5
        SAFETY_DISTANCE = 0.75
        if (frontRange <= SAFETY_DISTANCE):
            velocity = MIN_SPEED
        elif velocity < 1:
            velocity = float(frontRange) * 1.25
        else:
            velocity = float(frontRange) * 1.75

        if velocity > MAX_SPEED:
            velocity = MAX_SPEED
        elif velocity < MIN_SPEED:
            velocity = MIN_SPEED
        
        # Debugging print statement to keep ontop of what car is doing. 
        print("Bestpoint: ", farthestPoint, ", radians: ", angle, " degrees: ", float(angle*180/math.pi), ", velocity: ", velocity)


        drive_msg = AckermannDriveStamped()

        DRIVE = True

        if (DRIVE):
            drive_msg.drive.steering_angle = angle
            drive_msg.drive.speed = velocity
            self.drive_pub.publish(drive_msg)
        else: # used for debugging, don't have to restart ROS simulation to get car to stop moving. Allows for stopping the car when its making bad decisions and enabling the debug statements in
            # pre process to get complete view of ranges and what is failing. 
            drive_msg.drive.steering_angle = 0.0
            drive_msg.drive.speed = 0.0
            self.drive_pub.publish(drive_msg)


def main(args=None):
    rclpy.init(args=args)
    print("GapFollow Initialized")
    reactive_node = ReactiveFollowGap()
    rclpy.spin(reactive_node)

    reactive_node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()