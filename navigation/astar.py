import heapq
import pymap3d
import numpy as np
import math
from geometry_msgs.msg import Twist
from scipy import ndimage
from navigation.context import Context
from navigation.trajectory import Trajectory
from navigation.coordinate_utils import ij_to_cartesian, cartesian_to_ij, d_calc, segment_path, is_high_cost_point


class SpiralEnd(Exception):
    """
    Raised when there are no more points left in the search spiral.
    """

    pass


class NoPath(Exception):
    """
    Raised when an A* path cannot be found.
    """

    pass


class OutOfBounds(Exception):
    """
    Raised when the rover or its destination is out of bounds of the costmap
    """

    pass


class AStar:
    context: Context
    TRAVERSABLE_COST: float
    COSTMAP_THRESH: float

    def __init__(self, context: Context) -> None:
        self.context = context
        self.TRAVERSABLE_COST = self.context.node.get_parameter("search.traversable_cost").value
        self.COSTMAP_THRESH = self.context.node.get_parameter("costmap.costmap_thresh").value

    @staticmethod
    def return_path(came_from: dict[tuple, tuple], current_pos: tuple):
        """
        Reconstruct path after the A* search algorithm finishes.
        :param came_from: Dictionary mapping from each node to where we came from.
        :param current_pos: (i, j) coordinates of the current position.
        :return: List of (i, j) coordinates representing the shortest path from start to finish.
        """
        path = []
        pos = current_pos
        while pos:
            path.append(pos)
            if pos not in came_from:
                break
            pos = came_from[pos]
        return path[::-1]  # Reverse the path 

    @staticmethod
    def astar_helper(start_ij: tuple, end_ij: tuple, costmap: np.ndarray, debug: bool) -> list | None:
        """
        General use A* Algorithm: Find a path from start to end on a cost map.
        :param start_ij: Starting cell in grid indicies (i, j)
        :param end_ij: Ending cell in grid indicies (i, j)
        :param costmap: Costmap grid
        :return: List of A* coordinates in occupancy grid (i, j) or None if no path can be found
        """

        if start_ij == end_ij:
            return [end_ij]

        came_from: dict[tuple, tuple] = {}
        g_scores: dict[tuple, float] = {start_ij: 0.0}
        f_scores: dict[tuple, float] = {start_ij: d_calc(start_ij, end_ij)}

        open_set: list[tuple] = []
        heapq.heappush(open_set, (f_scores[start_ij], start_ij))
        adjacent_squares = np.array([[0, -1], [0, 1], [-1, 0], [1, 0], [-1, -1], [-1, 1], [1, -1], [1, 1]])
        debug_list = []

        while open_set:
            current_f, current = heapq.heappop(open_set)
            #Check to see if the f score of the top value on the heap is actually the fastest way to get to that cell
            if(current_f > f_scores[current]):
                continue

            if current == end_ij:
                return AStar.return_path(came_from, current)

            if debug:
                debug_list.append(AStar.return_path(came_from, current))

            for rel_pos in adjacent_squares:
                neighbor_pos = tuple(np.array(current) + rel_pos)

                # Ensure within grid bounds
                if not (0 <= neighbor_pos[0] < costmap.shape[0] and 0 <= neighbor_pos[1] < costmap.shape[1]):
                    continue

                d = 1.0 if rel_pos[0] == 0 or rel_pos[1] == 0 else np.sqrt(2)
                cost = max(costmap[neighbor_pos[0], neighbor_pos[1]], 1)

                tentative_g_score = g_scores[current] + d * cost

                if neighbor_pos not in g_scores or tentative_g_score < g_scores[neighbor_pos]:
                    came_from[neighbor_pos] = current
                    g_scores[neighbor_pos] = tentative_g_score
                    f_scores[neighbor_pos] = tentative_g_score + d_calc(neighbor_pos, end_ij)
                    #Want to push new value in regardless, we will skip it if the f-score is too high
                    heapq.heappush(open_set, (f_scores[neighbor_pos], neighbor_pos))

        raise NoPath("No path could be found to the destination.")

    def a_star(self, start: np.ndarray, end: np.ndarray, global_astar: bool = False, use_global_data: bool = False, debug: bool = False) -> list | None:
        """
        A* Algorithm: Find a path from start to end in the costmap using f(n) = g(n) + h(n).
        :param start: Rover pose in cartesian coordinates.
        :param end: Next point in the spiral trajectory in cartesian coordinates.
        :param debug: If True, returns the path at each step for debugging.
        :return: List of A* coordinates in occupancy grid (i, j) or None if start equals end.
        :raises NoPath: If no path to the goal can be found.
        """
        if global_astar and use_global_data:
            raise ValueError("global_astar and use_global_data cannot both be True")
        costmap = self.context.env.dem_cost_map if global_astar else self.context.env.cost_map
        costmap2d = costmap.data
        if use_global_data:
            x, y, _ = pymap3d.geodetic2enu(
                self.context.node.get_parameter("dem_costmap.top_left_lat").value,
                self.context.node.get_parameter("dem_costmap.top_left_lon").value,
                0,
                self.context.node.get_parameter("ref_lat").value,
                self.context.node.get_parameter("ref_lon").value,
                self.context.node.get_parameter("ref_alt").value,
                deg=True
            )

            dem_resolution = self.context.env.dem_cost_map.resolution
            local_resolution = costmap.resolution

            # Position of local costmap's bottom-left corner in DEM coordinates.
            column_left = math.floor((costmap.origin[0] - x) / dem_resolution)
            row_bottom = math.floor((y - costmap.origin[1]) / dem_resolution)

            # Calculate how many DEM cells cover the local costmap.
            dem_width = math.ceil(costmap.width * local_resolution / dem_resolution)
            dem_height = math.ceil(costmap.height * local_resolution / dem_resolution)

            # Extract the corresponding DEM region.
            row_start = row_bottom - dem_height + 1
            row_end = row_bottom + 1
            col_start = column_left
            col_end = column_left + dem_width

            if (
                row_start < 0
                or col_start < 0
                or row_end > self.context.env.dem_cost_map.height
                or col_end > self.context.env.dem_cost_map.width
            ):
                raise ValueError("Local costmap extends outside DEM boundaries")

            global_astar_array = self.context.env.dem_cost_map.data[
                row_start:row_end,
                col_start:col_end
            ]
            global_astar_array = global_astar_array.T[:, ::-1]

            # Upsample DEM to local costmap resolution.
            upsample_factor = round(dem_resolution / local_resolution)
            upsampled_cost_map = np.kron(global_astar_array, np.ones((upsample_factor, upsample_factor), dtype=np.float32))

            # Smooth the upsampled DEM.
            filter_size = 5
            filtered_cost_map = ndimage.uniform_filter(upsampled_cost_map, filter_size, mode="nearest")

            # Combine local and global costmaps.
            costmap2d = np.maximum(costmap2d, filtered_cost_map)
        # Convert start and end to occupancy grid coordinates
        start_ij = tuple(cartesian_to_ij(self.context, start, global_astar))
        end_ij = tuple(cartesian_to_ij(self.context, end, global_astar))
        return self.astar_helper(start_ij, end_ij, costmap2d, debug)


    def generate_trajectory(self, dest: np.ndarray, use_dem: bool = False, use_global_data: bool = False) -> Trajectory:
        """
        Generates a Trajectory object for the path from the rover's current position to the destination.
        :param context: Context object.
        :param dest: Destination point in cartesian coordinates.
        :return: Trajectory object.
        """
        start_time = self.context.node.get_clock().now()
        rover_SE3 = self.context.rover.get_pose_in_map()
        if rover_SE3 is None:
            self.context.node.get_logger().warn("Rover has no pose, cannot astar...")
            self.context.rover.send_drive_command(Twist())
            return Trajectory(np.array([]))

        rover_position_in_map = rover_SE3.translation()[:2]

        if use_dem:
            costmap_length_x = self.context.env.dem_cost_map.data.shape[0]
            costmap_length_y = self.context.env.dem_cost_map.data.shape[1]
        else:
            costmap_length_x = self.context.env.cost_map.data.shape[0]
            costmap_length_y = self.context.env.cost_map.data.shape[1]
        rover_ij = cartesian_to_ij(self.context, rover_position_in_map, use_dem)
        dest_ij = cartesian_to_ij(self.context, dest, use_dem)

        if not (0 <= int(dest_ij[0]) < costmap_length_x and 0 <= int(dest_ij[1]) < costmap_length_y) or not (
            0 <= int(rover_ij[0]) < costmap_length_x and 0 <= int(rover_ij[1]) < costmap_length_y
        ):
            raise OutOfBounds("Rover/destination outside of costmap")

        trajectory = Trajectory(np.array([]))
        self.context.rover.send_drive_command(Twist())  # Stop while planning

        try:
            occupancy_list = self.a_star(rover_position_in_map, dest, use_dem, use_global_data)
        except SpiralEnd:
            trajectory.reset()
            occupancy_list = None
        except NoPath:
            self.context.node.get_logger().info("No path found")
            trajectory.reset()
            return Trajectory(np.array([]))
            # raise NoPath

        if occupancy_list is not None:
            cartesian_coords = ij_to_cartesian(self.context, np.array(occupancy_list), use_dem)
            # Exclude the first point since it should be the rover's starting position
            if len(cartesian_coords) >= 1:
                trajectory = Trajectory(np.hstack((cartesian_coords, np.zeros((cartesian_coords.shape[0], 1)))))
        else:
            # If occupancy_list is None, no path is needed (start == end).
            trajectory = Trajectory(np.array([]))

        self.context.node.get_logger().info(
            f"A-Star pathplanning took {(self.context.node.get_clock().now() - start_time).nanoseconds / 10e9} seconds"
        )
        return Trajectory(trajectory.coordinates[1:]) if len(trajectory.coordinates) > 1 else trajectory
