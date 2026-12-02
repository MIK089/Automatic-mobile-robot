import rclpy
import math
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from ai_edge_litert.interpreter import Interpreter
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
import message_filters
import numpy as np
import threading


class AutonomousMode(Node):

    def __init__(self):
        super().__init__('autonomous_mode')
        # Initialize target position as None
        self.lock = threading.Lock()
        self.target_position = None
        self.scan_detail = None
        self.destination_detail = None
        self.position_threshold = 0.7
        self.done = False  # Flag to indicate if the target has been reached

        # Start a separate thread to handle live terminal input
        self.input_thread = threading.Thread(target=self.read_keyboard_input, daemon=True)
        self.input_thread.start()
        
        # qos =   # best effort; compatible with reliable publishers too
        self.scan_subscriber  = message_filters.Subscriber(self, LaserScan, '/scan',    qos_profile=qos_profile_sensor_data)
        self.odom_subscriber  = message_filters.Subscriber(self, Odometry,  '/odom_rf2o',    qos_profile=qos_profile_sensor_data)
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [self.scan_subscriber, self.odom_subscriber],
            queue_size=20,
            slop=0.1,                # max time difference (s) between the two messages
            allow_headerless=True,   
        )
        self.sync.registerCallback(self.inference) 

        self.publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)
        # timer_period = 0.5  # seconds
        # self.timer = self.create_timer(timer_period, self.timer_callback)
        self.i = 0


    def read_keyboard_input(self):
        while rclpy.ok():
            try:
                text = input("Enter target x,y,theta (cm,cm,deg): ").strip()
                x, y, theta = map(float, text.split(','))
                print(f'{text}')
            except ValueError:
                print("Expected: x,y,theta")
                continue
            except EOFError:
                self.get_logger().error("stdin closed, keyboard input unavailable (are you using ros2 launch?)")
                break
            with self.lock:
                self.target_position = [x/100, y/100, np.radians(theta)]
                print(f"{self.target_position}")
            break  # Exit the loop after setting the target position


    def process_laserscan(self, scan_msg):
        # Process the LaserScan message
        laser_scan = [round(r, 2) if np.isfinite(r) and (r >= scan_msg.range_min and r <= scan_msg.range_max) else 0.0 for r in scan_msg.ranges]  # Replace NaN and Inf with 0.0
        # laser_scan = [round(r, 2) for r in scan_msg.ranges if not (r < scan_msg.range_min or r > scan_msg.range_max)]
        if len(laser_scan) < 400:
            laser_scan.extend([0.0] * (400 - len(laser_scan)))  # Pad with zeros if less than 400 valid ranges
        return laser_scan[:400]  # Return only the first 400 valid ranges


    def absolute_to_relative(self, absolute_position):
        '''Convert absolute coordinates to relative coordinates'''
        # absolute_position from rf2o odometry: [x, y, theta]
        absolute_pos = np.array([absolute_position[0], absolute_position[1], absolute_position[2]])

        # target position from user's input: [x , y, theta]
        target_position = self.target_position
        target_pos = np.array([target_position[0], target_position[1], target_position[2]])

        relative_pos = target_pos - absolute_pos

        orientation_matrix = np.array(
            [[np.cos(absolute_position[2]), np.sin(absolute_position[2]), 0],
            [-np.sin(absolute_position[2]), np.cos(absolute_position[2]), 0],
            [0, 0, 1]]
            )
        
        relative_coordinates = np.matmul(orientation_matrix, relative_pos.reshape(3, 1))
        relative_coordinates = relative_coordinates.flatten().tolist()

        relative_xcoordinate = round(relative_coordinates[0], 2)
        relative_ycoordinate = round(relative_coordinates[1], 2)
        relative_orientation = round(relative_coordinates[2], 2)

        return relative_xcoordinate, relative_ycoordinate, relative_orientation 


    def prepare_tensor(self, array, detail):
        array = np.asarray(array, dtype=np.float32)
        array = array.reshape(detail["shape"])
        dtype = detail["dtype"]
        if dtype in (np.int8, np.uint8):
            scale, zero_point = detail["quantization"]
            array = np.round(array / scale + zero_point)
            info = np.iinfo(dtype)
            array = np.clip(array, info.min, info.max)
        return array.astype(dtype)


    def inference(self, scan_msg, odom_msg):
        
        if self.target_position is None:
            self.get_logger().warn("No target set yet", throttle_duration_sec=20.0)
            return

        if self.done:
            return

        # Get LaserScan data
        laser_scan = self.process_laserscan(scan_msg)

        # Get Odometry data
        odom_position = [odom_msg.pose.pose.position.x, odom_msg.pose.pose.position.y, odom_msg.pose.pose.orientation.z]

        # Convert absolute coordinates to relative coordinates
        relative_x, relative_y, relative_angle = self.absolute_to_relative(odom_position)
        
        relative_position = [relative_x, relative_y, relative_angle]

        # Call the inference function       
        interpreter = Interpreter(model_path='/home/articulatedrobot/robot_ws/src/autonomous_mode/autonomous_mode/model.tflite')    # , num_threads=4)
        interpreter.allocate_tensors()

        input_details = interpreter.get_input_details()    
        output_details = interpreter.get_output_details()

        for d in input_details:
            if "lidar" in d["name"]:
                self.scan_detail = d
            elif "target" in d["name"]:
                self.destination_detail = d

        interpreter.set_tensor(self.scan_detail["index"], self.prepare_tensor(laser_scan, self.scan_detail))
        interpreter.set_tensor(self.destination_detail["index"], self.prepare_tensor(relative_position, self.destination_detail))
        interpreter.invoke()

        prediction = interpreter.get_tensor(output_details[0]["index"])[0]
        pred_1, pred_2 = prediction

        distance = math.hypot(relative_x, relative_y)
        reached = (distance < self.position_threshold)

        msg = Twist()
        msg.linear.x = float(-pred_1)
        msg.angular.z = float(pred_2)
        self.publisher_.publish(msg)
        self.get_logger().info('Publishing: "%s, %s"' % (msg.linear.x, msg.angular.z))
        self.i += 1

        if reached:
            self.done = True
            self.get_logger().info("Target reached. Stopping the robot.")
            pred_1, pred_2 = 0.0, 0.0  # Stop the robot
            self.shutdown_node()  # Optionally, you can shut down the node if the target is reached



def shutdown_node(self):
    raise SystemExit


def main(args=None):
    rclpy.init(args=args)

    autonomous_mode = AutonomousMode()

    rclpy.spin(autonomous_mode)

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    autonomous_mode.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()