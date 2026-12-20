import rclpy
import tf2_ros
from nav_msgs.msg import Path
from scipy.spatial.transform import Rotation as R
import math
from rclpy.node import Node
from geometry_msgs.msg import Twist


class Controller(Node):

    def __init__(self):
        super().__init__("controller_node") #initiliaze the node name

        self.command_time = 0.05

        self.path_subscriber = self.create_subscription(Path,"/shortest_path_Astar", self.path_callback,1)
        #self.path_subscriber = self.create_subscription(Path,"/planned_path", self.path_callback,1)
        self.command_publisher = self.create_publisher(Twist, "cmd_vel",1)
        self.command_timer = self.create_timer(self.command_time, self.main_loop)

        #create a buffer and a listener to store all transformation and pose data between frames for recent timestamps
        self.transforms_buff = tf2_ros.Buffer()
        self.transforms_storer = tf2_ros.TransformListener(self.transforms_buff, self)

        # runtime state
        self.downs_path = []
        self.goal_cell = 0

        self.get_logger().info("Path controller node started!") #log starting message

    
    def path_callback(self, msg):

        path_points = []

        for pose in msg.poses:
            x_point = pose.pose.position.x
            y_point = pose.pose.position.y
            
            path_points.append((x_point,y_point))

        if len(path_points) == 0:
            #self.stop_robot()
            return

        self.downs_path = path_points[::4]

        last_pt = path_points[-1]
        if len(self.downs_path) == 0 or self.downs_path[-1] != last_pt:
            self.downs_path.append(path_points[-1])

        self.goal_cell = 0

    '''
    def stop_robot(self):
        msg = Twist()
        msg.linear.x = 0
        msg.angular.z = 0
    '''


    def robot_position(self):
        try:
       
            robot_xy = self.transforms_buff.lookup_transform("map","base_link",rclpy.time.Time())
            
            x_pos = robot_xy.transform.translation.x
            y_pos = robot_xy.transform.translation.y

            q_components = robot_xy.transform.rotation

            quat = [q_components.x, q_components.y, q_components.z, q_components.w]
            # convert from quaternion to rpy
            rotation_mat = R.from_quat(quat)
            _, _, yaw = rotation_mat.as_euler('xyz', degrees=False)  # roll, pitch and yaw

            return x_pos, y_pos, yaw
        except:
            return None


    def main_loop(self):

        pose = self.robot_position()
        if pose is None:
            self.command_publisher.publish(Twist())
            return

        x, y, yaw = pose

        # if no path available or robot reached end, stop
        if not self.downs_path or self.goal_cell >= len(self.downs_path):
            self.command_publisher.publish(Twist())
            return

        #gets the desired next position in the path
        x_next, y_next = self.downs_path[self.goal_cell]

        x_diff = x_next - x
        y_diff = y_next - y

        #translational p-control distance
        eucl_dist = math.sqrt(x_diff**2 + y_diff**2)

        # look ahead distance tuned
        if eucl_dist < 0.12:
            self.goal_cell += 1
            self.command_publisher.publish(Twist())
            return

        angle = math.atan2(y_diff,x_diff) - yaw

        norm_angle = math.atan2(math.sin(angle), math.cos(angle))

        msg = Twist()
        thresh_angle = 0.25

        # angle threshold
        if abs(norm_angle) > thresh_angle:

            msg.linear.x = 0.0
            msg.angular.z = 0.55 if norm_angle > 0 else -0.55

        else:
            msg.linear.x = 0.10
            msg.angular.z = 0.0

        self.command_publisher.publish(msg)



def main(args = None):

    rclpy.init(args = args)
    path_controller = Controller()
    rclpy.spin(path_controller)
    path_controller.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

