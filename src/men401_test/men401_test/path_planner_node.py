import rclpy, math, heapq
from rclpy.node import Node
from nav_msgs.msg import Path, OccupancyGrid
from geometry_msgs.msg import PoseStamped
import tf2_ros


class Planner(Node):
    def __init__(self):
        super().__init__("path_planner")

        self.transform_buff = tf2_ros.Buffer()
        self.get_transform = tf2_ros.TransformListener(self.transform_buff, self)
        self.map_subscriber = self.create_subscription(OccupancyGrid, "/global_costmap/costmap", self.mapping_callback, 1)
        self.path_pub = self.create_publisher(Path, "/shortest_path_Astar", 1)

        self.refresh_path = 4.0 #regenerate the path every 4 seconds
        self.path_update = self.create_timer(self.refresh_path, self.main_planning_loop)


        #User settings on end goal and end radius
        self.exit_x = 3.0
        self.exit_y = 2.0
        self.exit_radius = 0.22 #radius around the end point at which robot stops
        self.global_costmap = None #initialize the global cost map to None

        self.get_logger().info("Path planner node started!") #log starting message


    def cartesian2cell_conv(self,x,y,config):
        map = self.global_costmap.info
        if config == "cart2cell":
            x_cell = int((x - map.origin.position.x) / map.resolution)
            y_cell = int((y - map.origin.position.y) / map.resolution)
            return(x_cell,y_cell)

        elif config == "cell2cart":
            x_cart = (x + 0.5) * map.resolution + map.origin.position.x
            y_cart = (y + 0.5) * map.resolution + map.origin.position.y
            return(x_cart,y_cart)
           
        else:
            print('No valid conversion was chosen!')

    def is_white_cell(self, x, y):

        white = False

        cell_value_thresh = 60
        w = self.global_costmap.info.width
        h = self.global_costmap.info.height

        if x < 0 or y < 0 or x >= w or y >= h:
            return False
        
        cell_cost = self.global_costmap.data[self.flatten_costmap(x,y)]
        if 0 <=cell_cost<cell_value_thresh:
            white = True
        
        else:
            white = False
        return white

    
    def flatten_costmap(self,x,y):
        one_d_cm = y * self.global_costmap.info.width + x
        return one_d_cm
    

    def manhattan_distance(self, x1, x2):
        return abs(x1[0] - x2[0]) + abs(x1[1] - x2[1])


    def potential_cells(self, i,j):
        free_cells = []
        if self.is_white_cell(i+1, j):
            free_cells.append((i+1, j))

        if self.is_white_cell(i-1, j):
            free_cells.append((i-1, j))

        if self.is_white_cell(i, j+1):
            free_cells.append((i, j+1))

        if self.is_white_cell(i, j-1):
            free_cells.append((i, j-1))

        return free_cells


    def A_star(self, start_cell, end_cell):

        unexplored_cells = []
        heapq.heappush(unexplored_cells, (0, start_cell))

        parent_list = {}
        g = {start_cell: 0}

        while len(unexplored_cells)!=0:

            _, cell_ex = heapq.heappop(unexplored_cells)

            if cell_ex == end_cell:

                shortest_path = []

                while cell_ex in parent_list:
                    shortest_path.append(cell_ex)
                    cell_ex = parent_list[cell_ex]

                shortest_path.append(start_cell)
                return shortest_path [::-1]

            for cell in self.potential_cells(cell_ex[0],cell_ex[1]):

                next_cell_cost = g[cell_ex] + 1

                if cell not in g or next_cell_cost < g[cell]:
                    g[cell] = next_cell_cost
                    parent_list[cell] = cell_ex

                    total_score = g[cell] + self.manhattan_distance(cell, end_cell)
                    heapq.heappush(unexplored_cells, (total_score, cell))
        return None
    
    def mapping_callback(self, msg):
        self.global_costmap = msg #store the global cost map

    def get_robot_position(self):
        frame = self.transform_buff.lookup_transform("map", "base_link", rclpy.time.Time())
        x_pos = frame.transform.translation.x
        y_pos = frame.transform.translation.y

        return x_pos, y_pos
    

    def choose_last_cell(self, start_cell):
        goal = self.cartesian2cell_conv(self.exit_x, self.exit_y,config = "cart2cell")

        if self.is_white_cell(goal[0], goal[1]):
            if self.manhattan_distance(start_cell,goal) < 9:
                return goal
 
            for c in [
                (goal[0] - 1, goal[1]),
                (goal[0], goal[1] - 1),
                (goal[0] - 2, goal[1]),
                (goal[0], goal[1] - 2)
            ]:
                if self.is_white_cell(c[0], c[1]):
                    return c
            

            return goal

        best_cell = None
        best_score = 9999

        h = self.global_costmap.info.height
        w = self.global_costmap.info.width

        for y in range(h):
            for x in range(w):

                if not self.is_white_cell(x, y):
                    continue

                dist_robot = self.manhattan_distance(start_cell, (x, y))

                if dist_robot < 8:
                    continue

                dist_exit = self.manhattan_distance((x, y), goal)

                if dist_exit < best_score:
                    best_score = dist_exit
                    best_cell = (x, y)

        return best_cell
    

    def path_publisher(self, cells):
        msg = Path()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()

        for i, j in cells:
            x, y = self.cartesian2cell_conv(i, j,config = "cell2cart")

            p = PoseStamped()
            p.header.frame_id = "map"
            p.header.stamp = msg.header.stamp
            p.pose.position.x = x
            p.pose.position.y = y
            p.pose.orientation.w = 1.0

            msg.poses.append(p)

        self.path_pub.publish(msg)
        

    def main_planning_loop(self):

        robot_position = self.get_robot_position()
        
        dx = robot_position[0] - self.exit_x
        dy = robot_position[1] - self.exit_y
        eucl_dist = math.sqrt(dx**2 + dy**2)

        if eucl_dist < self.exit_radius:
            self.path_publisher([])
            return

        x = robot_position[0]
        y = robot_position[1]

        start_cell = self.cartesian2cell_conv(x, y,config="cart2cell")

        if not self.is_white_cell(start_cell[0], start_cell[1]):
            return

        goal_cell = self.choose_last_cell(start_cell)

        if goal_cell is None:
            return
            
        shortest_path = self.A_star(start_cell, goal_cell)
        

        self.path_publisher(shortest_path)
        self.get_logger().info(f"Published path with {len(shortest_path)} points")


def main(args=None):
    rclpy.init(args=args)
    planner_node = Planner()
    rclpy.spin(planner_node)
    planner_node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()