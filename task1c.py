#!/usr/bin/env python3
# This script will publish to /delta_twist_cmds.

import rclpy
import numpy as np
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener
from geometry_msgs.msg import TransformStamped
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
import time

def quat_error(q_target,q_current):
    w_t = q_target[0]
    x_t =  q_target[1]
    y_t = q_target[2]
    z_t = q_target[3]
    w_c = q_current[0]
    x_c = q_current[1]
    y_c = q_current[2]
    z_c = q_current[3]
    qc_i = [w_c,-x_c,-y_c,-z_c]

    w_error = w_t*w_c - x_t*(-x_c) - y_t*(-y_c) - z_t*(-z_c)
    x_error = w_t*(-x_c) + x_t*(w_c) + y_t*(-z_c) - z_t*(-y_c)
    y_error = w_t*(-y_c) - x_t*(-z_c) + y_t*(w_c) + z_t*(-x_c)
    z_error = w_t*(-z_c) + x_t*(-y_c) - y_t*(-x_c) + z_t*(w_c)

    theta = 2*np.arccos(np.clip(w_error, -1.0,1.0))
    if abs(np.sin(theta/2)) < 1e-6:
        axis = np.array([0.0,0.0,0.0])
    else:
        axis = np.array([x_error,y_error,z_error])/np.sin(theta/2)
    error = theta*axis
    return error


def x_quaterion_to_euler(w,x,y,z):
     t0 = 2*(w*x+z*y) 
     t1 = 1 - 2*(x*x+y*y)
     roll = np.arctan2(t0,t1)
     return roll

def y_quaterion_to_euler(w,x,y,z):
     t2 = 2*(w*y-z*x) 
     t2 = np.clip(t2, -1.0,1.0)
     pitch = np.arcsin(t2)
     return pitch

def z_quaterion_to_euler(w,x,y,z):
     t3 = 2*(w*z+x*y) 
     t4 = 1 - 2*(z*z+y*y)
     yaw = np.arctan2(t3,t4)
     return yaw


class ArmServoNode(Node):
    def __init__(self):
        super().__init__('arm_servo_node')
        # Publisher for delta twist commands
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(Twist, '/delta_twist_cmds', 10)
        self.P1 = [0.0, 0.0, 0.0]  
        self.q = None # intializing the joint angles 
        
        self.Qx = 0.0
        self.Qy = 0.0
        self.Qz = 0.0
        self.r32 = 0.0
        self.r11 = 0.0 
        self.r33 = 0.0
        self.r21 = 0.0

        self.wavepoint= [[-0.214, -0.332, 0.4448,0.707, 0.028, 0.034, 0.707],
                         [-0.214, -0.532, 0.557,0.707, 0.028, 0.034, 0.707],
                         [0.1204,-0.090, 0.4448, 0.029, 0.997 , 0.045 , 0.033], # could be the frst one,
                        [ -0.159, 0.501, 0.415 ,0.029, 0.997, 0.045,0.033 ],
                        [-0.401, 0.110, 0.415,0.129, 0.897, 0.145,0.033 ],
                        [-0.806, 0.010, 0.182,-0.684, 0.726, 0.05, 0.008]] # could be the first one
        #self.P3_gain = [0.75,0.3625,0.9,0.1,0.1,0.1]
        #self.P2_gain = [0.75,0.3625,0.9,0.1,0.1,0.1]
        self.gains  = [[0.5,0.2,0.0 , 0.0, -0.2 , 0.0],
                    [0.0,1.2,0.4 , 0.1, -0.2 , 0.1],
                    [0.3,0.43,0.1122,-0.2,-0.2,-0.1],
                    [0.3,0.64,0.1359,-1.2,-0.9,0.9],
                    [0.45,0.4,0.233,0.1,0.5,0.5],
                    [0.647,0.491,0.233,-0.2,0.1,0.1]]
                    #first correct gain  = [0.78,0.15,0.9 , 0.9, 0.9 , 0.3],
                    #seconf correct gain  = [0.3,0.15,0.4 , 0.6, 0.6 , 0.3]
        self.current_idx = 0  
        self.reached_count = 0


        # Initialize orientation variables
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0

        # Initialize desired/input values
        self.input_roll1 = 0.0
        self.input_pitch1 = 0.0
        self.input_yaw1 = 0.0
        self.input_roll2 = 0.0
        self.input_pitch2 = 0.0
        self.input_yaw2 = 0.0


        self.timer_period = 0.9  # seconds

        self.timer = self.create_timer(self.timer_period, self.publish_twist)
    
    def move_wavepoint(self,P,P_gain):
        self.input_roll2 = x_quaterion_to_euler(P[3],P[4],P[5],P[6])
        self.input_pitch2 = y_quaterion_to_euler(P[3],P[4],P[5],P[6])
        self.input_yaw2 = z_quaterion_to_euler(P[3],P[4],P[5],P[6])
        q_target = P[3:7]
        q_current = [self.w,self.x,self.y,self.z]

        error = quat_error(q_target,q_current)

        print(f"here is the errors : {error[0]},{error[1]},{error[2]}")
 
        if (abs(P[0] - self.Qx) < 0.15 and abs(P[1] - self.Qy) < 0.15 and abs(P[2] - self.Qz) < 0.15 and np.linalg.norm(error)<0.15): 
            stop_msg = Twist()
            self.pub.publish(stop_msg)   
            time.sleep(1)
            return True  
 

        msg2 = Twist()
        msg2.linear.x = P_gain[0]*(P[0] - self.Qx)
        msg2.linear.y = P_gain[1]*(P[1] - self.Qy)
        msg2.linear.z = P_gain[2]*(P[2] - self.Qz)
        msg2.angular.x = -P_gain[3]*error[0]
        msg2.angular.y = -P_gain[4]*error[1]
        msg2.angular.z = -P_gain[5]*error[2]
        self.pub.publish(msg2)
        #print(f"here is the velocity : {0.71*self.P2[0] - self.Qx}, {0.31*self.P2[1] - self.Qy}, {0.901*self.P2[2] - self.Qz}")
        #self.get_logger().info(f"meet is Publishing forward twist command")
        return False




    def publish_twist(self):
        try:
            # 3. Lookup transform from 'base_link' to 'ee_link'
            t: TransformStamped = self.tf_buffer.lookup_transform(
                'base_link',  # target frame
                'ee_link',    # source frame
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=1.0)
            )
            
            # 4. Store translation and rotation in variables
            self.Qx = float(t.transform.translation.x)
            self.Qy = float(t.transform.translation.y)
            self.Qz = float(t.transform.translation.z)
            self.w = float(t.transform.rotation.w)
            self.x = float(t.transform.rotation.x)
            self.y = float(t.transform.rotation.y)
            self.z = float(t.transform.rotation.z)

            
            self.roll= x_quaterion_to_euler(float(t.transform.rotation.w),
                            float(t.transform.rotation.x),
                            float(t.transform.rotation.y),
                            float(t.transform.rotation.z))
            self.pitch= y_quaterion_to_euler(float(t.transform.rotation.w),
                            float(t.transform.rotation.x),
                            float(t.transform.rotation.y),
                            float(t.transform.rotation.z))
            self.yaw= z_quaterion_to_euler(float(t.transform.rotation.w),
                            float(t.transform.rotation.x),
                            float(t.transform.rotation.y),
                            float(t.transform.rotation.z))
            print(f"here is the : {self.Qx} , {self.Qy} , {self.Qz}" )
            print(f" here is the roll: {t.transform.rotation.w},{t.transform.rotation.x},{t.transform.rotation.y},{t.transform.rotation.z}")
            # print(f" here is the self.roll: {self.roll},{self.input_roll2},{self.pitch},{self.input_pitch2},{self.yaw},{self.input_yaw2}")
            #self.get_logger().info(f"EE Position: {self.ee_pos}, Orientation: {self.ee_quat}")
            
        except Exception as e:
            self.get_logger().warn(f"Transform not found: {e}")
            return
        
        if self.current_idx < len(self.wavepoint):
            P = self.wavepoint[self.current_idx]
            P_gain = self.gains[self.current_idx]
            reached = self.move_wavepoint(P,P_gain)
            if reached:
                self.get_logger().info(f"wavepoint {self.current_idx +1} reached ")
                self.current_idx = self.current_idx+1
                if self.current_idx >= len(self.wavepoint):
                    self.get_logger().info("all wavepoint reached ")
                    self.pub.publish(Twist())
        else:
            self.pub.publish(Twist())

        self.base_pos = [ 1.38496, -1.95421, 0.253,0,0,0]


    
def main(args=None):
    rclpy.init(args=args)
    node = ArmServoNode()
    rclpy.spin(node)

if __name__ == "__main__":
    main()


#  Dh_para = [ q1 0.089159 0       0;
#         q2 0        -pi/2   0;
#         q3 0         0     -0.425;
#         q4 0.10915   0     -0.3922;
#         q5 0.09465   pi/2   0;
#         q6 0.0823    pi/2   0;];


#new corrected DH parameter

#  Dh_para_cor = [ q1 0.089159 pi/2       0;
#         q2 0        0   -0.425;
#         q3 0         0     -0.39225;
#         q4 0.10915   pi/2     0;
#         q5 0   -pi/2   0;
#         q6 0.0823    0   0;];

