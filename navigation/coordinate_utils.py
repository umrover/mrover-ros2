import numpy as np
from navigation.context import Context
from rclpy.duration import Duration
from rclpy.time import Time
from std_msgs.msg import Header
from navigation.trajectory import Trajectory
from navigation.smoothing import smoothing
from lie import SE3


def cartesian_to_ij(context: Context, cart_coord: np.ndarray, use_dem : bool = False) -> np.ndarray:
    """
    Convert real world cartesian coordinates (x, y) to coordinates in the occupancy grid (i, j)
    using formula floor(v - (WP + [-W/2, H/2]) / r) * [1, -1]
    v: (x,y) coordinate
    WP: origin
    W, H: grid width, height (meters)
    r: resolution (meters/cell)
    :param cart_coord: array of x and y cartesian coordinates
    :return: array of i and j coordinates for the occupancy grid
    """
    if use_dem:
        origin = context.dem_cost_map.origin
        resolution = context.dem_cost_map.resolution

        row = np.floor(
            (origin[1] - cart_coord[1]) / resolution
        ).astype(np.int32)

        col = np.floor(
            (cart_coord[0] - origin[0]) / resolution
        ).astype(np.int32)

        return np.array([row, col], dtype=np.int32)

    return np.floor(
        (cart_coord[0:2] - context.cost_map.origin)
        / context.cost_map.resolution
    ).astype(np.int32)

def ij_to_cartesian(context: Context, ij_coords: np.ndarray, use_dem : bool = False) -> np.ndarray:
    """
    Convert coordinates in the occupancy grid (i, j) to real world cartesian coordinates (x, y)
    using formula (WP - [W/2, H/2]) + [j * r, i * r] + [r/2, -r/2] * [1, -1]
    WP: origin
    W, H: grid width, height (meters)
    r: resolution (meters/cell)
    :param ij_coords: array of i and j occupancy grid coordinates
    :return: array of x and y coordinates in the real world
    """
    if use_dem:
        origin = context.dem_cost_map.origin
        resolution = context.dem_cost_map.resolution

        x = origin[0] + (ij_coords[1] + 0.5) * resolution
        y = origin[1] - (ij_coords[0] + 0.5) * resolution

        return np.array([x, y])

    return (
        context.cost_map.origin
        + ij_coords * context.cost_map.resolution
        + context.cost_map.resolution / 2
    )


def d_calc(start: tuple, end: tuple) -> float:
    """
    Distance heuristic using euclidean distance.
    :param start: tuple of (i, j) coordinates for start node
    :param end: tuple of (i, j) coordinates for end node
    :return: euclidean distance between start and end nodes
    """
    return np.sqrt((start[0] - end[0]) ** 2 + (start[1] - end[1]) ** 2)


def vec_angle(self, v1: tuple, v2: tuple) -> float:
    """
    Calculates angle between two vectors
    """
    # Compute dot product and magnitudes
    dot_product = np.dot(v1, v2)
    magnitude_v1 = np.linalg.norm(v1)
    magnitude_v2 = np.linalg.norm(v2)

    # Calculate cosine of the angle
    cos_theta = dot_product / (magnitude_v1 * magnitude_v2)

    # Clamp the value to avoid numerical errors outside the range [-1, 1]
    cos_theta = np.clip(cos_theta, -1.0, 1.0)

    # Compute the angle in radians
    angle_rad = np.arccos(cos_theta)

    return abs(angle_rad)


def segment_path(context: Context, dest: np.ndarray, seg_len: float = 2.0):
    """
    Segment the path from the rover's current position to the current waypoint into equally spaced points

    Args:
        context (Context): The global context object
        seg_len (float, optional): The length of each segment of the path. Defaults to 2.

    Returns:
        Trajectory: The segmented path
    """

    rover_SE3 = context.rover.get_pose_in_map()
    assert rover_SE3 is not None
    rover_translation = rover_SE3.translation()[0:2]

    # Create a numpy array with the rover's current position and the waypoint position
    traj_path = np.array([rover_translation, dest])

    # Calculate the number of segments needed for the path
    num_segments: int = int(np.ceil(d_calc(tuple(dest), rover_translation) // seg_len))

    # If there is more than one segment, create the segments
    if num_segments > 0:

        # Calculate the direction vector from the rover to the waypoint
        direction = (dest - rover_translation) / num_segments

        # Create the segments by adding the direction vector to the rover's position
        traj_path = np.array([rover_translation + i * direction for i in range(0, num_segments + 1)])

    # Create a Trajectory object from the segmented path
    segmented_trajectory = Trajectory(np.hstack((traj_path, np.zeros((traj_path.shape[0], 1))))[1:])
    return segmented_trajectory

def segment_global_path(context: Context, list: Trajectory, seg_len = 1):
    smooth_traj = smoothing(list, context, True, True)
    output_traj = []
    for i in range(0, smooth_traj.size(), seg_len):
        output_traj.append(smooth_traj.get_point(i))
    if output_traj[- 1] != smooth_traj.get_last_point():
        output_traj.append(smooth_traj.get_last_point())
    return Trajectory(output_traj)



def is_high_cost_point(point: np.ndarray, context: Context) -> bool:
    cost_map = context.env.cost_map.data

    point_ij = cartesian_to_ij(context=context, cart_coord=point)

    if not (0 <= int(point_ij[0]) < cost_map.shape[0] and 0 <= int(point_ij[1]) < cost_map.shape[1]):
        context.node.get_logger().warn("Point is out of bounds in the costmap")
        return False
    return cost_map[int(point_ij[0])][int(point_ij[1])] > context.node.get_parameter("search.traversable_cost").value
