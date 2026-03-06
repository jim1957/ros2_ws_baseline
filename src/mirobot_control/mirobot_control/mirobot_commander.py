#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from time import sleep



class MirobotSender(Node):
    def __init__(self):
        super().__init__("mirobot_sender")
       

# WRITE YOUR PUBLISHER HERE TO PUBLISH JOINTS

        self.pub_cmd = self.create_publisher(Float64MultiArray, "send_joints", 10)
        
        #self.create_timer(5.0, self.control_step)
        
        self.get_logger().info("Sender Node Ready.")

      

# WRITE YOUR PUBLISHING CODE HERE TO PUBLISH JOINTS


    def send_joints(self, joints):
        """
        joints: list of 6 floats (radians)
        """
        cmd = Float64MultiArray()
        cmd.data = joints
    
        self.pub_cmd.publish(cmd)

        pass

    

def main(args=None):
    rclpy.init(args=args)
    
    sender = MirobotSender()

    # [J1, J2, J3, J4, J5, J6]
    
    
    home_pose = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    pose_A = [0.5, -0.2, 0.2, 0.0, 0.0, 0.0]
    pose_B = [-0.5, 0.3, 0.5, 0.0, 0.0, 0.0]

    sender.send_joints(home_pose)
    
    # TODO time delay 
    sleep(10)
    
    sender.send_joints(pose_A)
    
  # TODO time delay 
    sleep(10)
    sender.send_joints(pose_B)


    try:
        pass
    except KeyboardInterrupt:
        
        #TODO Is this the right plass to shut things down
        sender.destroy_node()
    finally:
        pass


if __name__ == "__main__":
    main()
