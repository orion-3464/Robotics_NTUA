#!/usr/bin/env python3

"""
Start ROS node to publish linear and angular velocities to mymobibot in order to perform wall following.
"""

# Ros handlers services and messages
import rospy, roslib
from std_msgs.msg import Float64
from sensor_msgs.msg import JointState
from sensor_msgs.msg import Range
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Twist
#Math imports
from math import sin, cos, atan2, pi, sqrt
from numpy.linalg import inv, det, norm, pinv
import numpy as np
import time as t

# from tf.transformations import euler_from_quaternion
# from tf.transformations import quaternion_matrix
# matrix = quaternion_matrix([1, 0, 0, 0])

def quaternion_to_euler(w, x, y, z):
    """Converts quaternions with components w, x, y, z into a tuple (roll, pitch, yaw)"""
    sinr_cosp = 2 * (w * x + y * z)
    cosr_cosp = 1 - 2 * (x**2 + y**2)
    roll = np.arctan2(sinr_cosp, cosr_cosp)

    sinp = 2 * (w * y - z * x)
    pitch = np.where(np.abs(sinp) >= 1, np.sign(sinp) * np.pi / 2, np.arcsin(sinp))

    siny_cosp = 2 * (w * z + x * y)
    cosy_cosp = 1 - 2 * (y**2 + z**2)
    yaw = np.arctan2(siny_cosp, cosy_cosp)

    return roll, pitch, yaw

class mymobibot_follower():
    """Class to compute and publish joints positions"""
    def __init__(self,rate):

        # linear and angular velocity (wrt body frame)
        self.velocity = Twist()
        # joints' states
        self.joint_states = JointState()
        # Sensors
        self.imu = Imu()
        self.imu_yaw = 0.0 # (-pi, pi]
        self.sonar_F = Range()
        self.sonar_FL = Range()
        self.sonar_FR = Range()
        self.sonar_L = Range()
        self.sonar_R = Range()

        # ROS SETUP
        # initialize subscribers for reading encoders and publishers for performing position control in the joint-space
        # Robot
        self.velocity_pub = rospy.Publisher('/mymobibot/cmd_vel', Twist, queue_size=1)
        self.joint_states_sub = rospy.Subscriber('/mymobibot/joint_states', JointState, self.joint_states_callback, queue_size=1)
        # Sensors
        self.imu_sub = rospy.Subscriber('/imu', Imu, self.imu_callback, queue_size=1)
        self.sonar_front_sub = rospy.Subscriber('/sensor/sonar_F', Range, self.sonar_front_callback, queue_size=1)
        self.sonar_frontleft_sub = rospy.Subscriber('/sensor/sonar_FL', Range, self.sonar_frontleft_callback, queue_size=1)
        self.sonar_frontright_sub = rospy.Subscriber('/sensor/sonar_FR', Range, self.sonar_frontright_callback, queue_size=1)
        self.sonar_left_sub = rospy.Subscriber('/sensor/sonar_L', Range, self.sonar_left_callback, queue_size=1)
        self.sonar_right_sub = rospy.Subscriber('/sensor/sonar_R', Range, self.sonar_right_callback, queue_size=1)

        #Publishing rate
        self.period = 1.0/rate
        self.pub_rate = rospy.Rate(rate)

        self.publish()

    #SENSING CALLBACKS
    def joint_states_callback(self, msg):
        # ROS callback to get the joint_states

        self.joint_states = msg
        # (e.g. the angular position of the left wheel is stored in :: self.joint_states.position[0])
        # (e.g. the angular velocity of the right wheel is stored in :: self.joint_states.velocity[1])

    def imu_callback(self, msg):
        # ROS callback to get the /imu

        self.imu = msg
        # (e.g. the orientation of the robot wrt the global frome is stored in :: self.imu.orientation)
        # (e.g. the angular velocity of the robot wrt its frome is stored in :: self.imu.angular_velocity)
        # (e.g. the linear acceleration of the robot wrt its frome is stored in :: self.imu.linear_acceleration)

        #quaternion = (msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w)
        #(roll, pitch, self.imu_yaw) = euler_from_quaternion(quaternion)
        (roll, pitch, self.imu_yaw) = quaternion_to_euler(msg.orientation.w, msg.orientation.x, msg.orientation.y, msg.orientation.z)

    def sonar_front_callback(self, msg):
        # ROS callback to get the /sensor/sonar_F

        self.sonar_F = msg
        # (e.g. the distance from sonar_front to an obstacle is stored in :: self.sonar_F.range)

    def sonar_frontleft_callback(self, msg):
        # ROS callback to get the /sensor/sonar_FL

        self.sonar_FL = msg
        # (e.g. the distance from sonar_frontleft to an obstacle is stored in :: self.sonar_FL.range)

    def sonar_frontright_callback(self, msg):
        # ROS callback to get the /sensor/sonar_FR

        self.sonar_FR = msg
        # (e.g. the distance from sonar_frontright to an obstacle is stored in :: self.sonar_FR.range)

    def sonar_left_callback(self, msg):
        # ROS callback to get the /sensor/sonar_L

        self.sonar_L = msg
        # (e.g. the distance from sonar_left to an obstacle is stored in :: self.sonar_L.range)

    def sonar_right_callback(self, msg):
        # ROS callback to get the /sensor/sonar_R

        self.sonar_R = msg
        # (e.g. the distance from sonar_right to an obstacle is stored in :: self.sonar_R.range)

    def ang_vel_z (self, ang_vel):
        self.velocity.angular.z = ang_vel

    # EXTENDED KALMAN FILTER
    def ekf_predict(self, state, P, v, dt): # state = [x,y,yaw]
        Q = np.diag([0.005, 0.005, 0.002]) # noise
        
        theta = state[2]

        # theoreical model without noise
        state_pred = state.copy()
        state_pred[0] += cos(theta) * v * dt
        state_pred[1] += sin(theta) * v * dt

        # Jacobian of motion model
        F = np.array([[1, 0, -sin(theta) * v * dt],
                    [0, 1,  cos(theta) * v * dt],
                    [0, 0, 1]])

        # predict covariance
        P_pred = F @ P @ F.T + Q
        return state_pred, P_pred

    def ekf_update(self, state_pred, P_pred, theta_measured):
        z = np.array([theta_measured])
        H = np.array([[0, 0, 1]])  # We're only measuring theta

        R_theta = np.array([[0.002]]) 

        # Measurement residual
        y = z - H @ state_pred

        # Normalize angle to [-pi, pi]
        y[0] = (y[0] + np.pi) % (2 * np.pi) - np.pi

        # Kalman gain
        S = H @ P_pred @ H.T + R_theta  # R_theta: measurement noise for theta
        K = P_pred @ H.T @ np.linalg.inv(S)

        # Updated state
        state_upd = state_pred + K @ y

        # Updated covariance
        P_upd = (np.eye(len(state_pred)) - K @ H) @ P_pred

        return state_upd, P_upd

    def publish(self):

        # set configuration
        self.velocity.linear.x = 0.0
        self.velocity.angular.z = 0.0
        tmp_rate = rospy.Rate(1)
        tmp_rate.sleep()
        print("The system is ready to execute your algorithm...")

        rostime_now = rospy.get_rostime()
        time_now = rostime_now.to_nsec()

        # current_F = self.sonar_F.range
        # prev_F = current_F 
        # current_FL = self.sonar_FL.range

        kp = -1.3
        kd = -0.0001   

        dF_desired = 0.5
        error_new = dF_desired - self.sonar_F.range
        error_old = error_new

        # Initial State and Covariance
        v = 0
        x = 0.0
        y = 0.0
        theta = 0.5752220392306207
        state = np.array([x,y,theta])
        P = np.eye(3) * 0.1

        with open('lin_vel_pid.txt', 'w') as file1, open('ang_vel.txt', 'w') as file2, open('position.txt', 'w') as file3:
            while not rospy.is_shutdown():
                
                # Update Sensor Readings
                dF = self.sonar_F.range 
                dFL = self.sonar_FL.range

                # Calculate error term
                error_new = dF_desired - dF      

                # Calculate time interval (in case is needed)
                time_prev = time_now
                rostime_now = rospy.get_rostime()
                time_now = rostime_now.to_nsec()
                dt = (time_now - time_prev)/1e9

                # Calculate Control Signal for linear velocity
                if dt == 0:
                    u_lin = kp * error_new + kd * (error_new - error_old)/1e-3
                else:
                    u_lin = kp * error_new + kd * (error_new - error_old)/dt
                            
                # Calculate Control Signal for angular velocity
                u_ang = 0.7 * (1/dF) + 0.4 * (1/dFL)

                # Update velocities
                self.velocity.angular.z = u_ang
                self.velocity.linear.x = u_lin

                # Update old error term
                error_old = error_new

                # Find (x,y) Coordinates of the Robot: Kalman Filter
                (roll, pitch, self.imu_yaw) = quaternion_to_euler(self.imu.orientation.w, self.imu.orientation.x, self.imu.orientation.y, self.imu.orientation.z)
                theta_measurement = self.imu_yaw

                v = v + self.imu.linear_acceleration.x * dt

                state_pred, P_pred = self.ekf_predict(state, P, v, dt)
                state, P = self.ekf_update(state_pred, P_pred, theta_measurement)
                x = state[0]
                y = state[1]

                # PLOTS
                lin_vel = f'{time_now},{dF},{error_new},{u_lin}'
                print(lin_vel, file=file1)

                ang_vel = f'{time_now},{dF},{dFL},{u_ang}'
                print(ang_vel, file=file2)

                pos = f'{x},{y}'
                print(pos, file=file3)

                # Publish the new joint's angular positions
                self.velocity_pub.publish(self.velocity)

                self.pub_rate.sleep()

    def turn_off(self):
        pass

def follower_py():
    # Starts a new node
    rospy.init_node('follower_node', anonymous=True)
    # Reading parameters set in launch file
    rate = rospy.get_param("/rate")

    follower = mymobibot_follower(rate)
    rospy.on_shutdown(follower.turn_off)
    rospy.spin()

if __name__ == '__main__':
    try:
        follower_py()
    except rospy.ROSInterruptException:
        pass
