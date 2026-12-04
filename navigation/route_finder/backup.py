import py_trees
import numpy as np
from py_trees.common import Status
from navigation.context import Context
from navigation.state import off_check
from navigation.behavior_tree.behavior_tree import Leaf
from geometry_msgs.msg import Twist, PoseStamped, Point
from navigation.trajectory import Trajectory

class NotArrivedTarget(Leaf):
    def __init__(self, node, ctx):
        super().__init__(node, ctx, "Not Arrived at Target?")

    def update(self) -> Status:
        if self.ctx.env.arrived_at_target:
            self.ctx.env.arrived_at_target = False
            return Status.SUCCESS
        else: return Status.FAILURE
        
class GenerateReverseTraj(Leaf):
    def __init__(self, node, ctx):
        super().__init__(node, ctx, "Generate Reverse Trajectory")
        self.STOP_THRESH = self.ctx.node.get_parameter("backup.stop_threshold").value
        self.DRIVE_FWD_THRESH = self.ctx.node.get_parameter("backup.drive_forward_threshold").value
        self.BACKUP_DIST = self.ctx.node.get_parameter("backup.backup_distance").value
        self.WAIT_TIME = self.ctx.node.get_parameter("backup.wait_time").value

    def update(self) -> Status:
        self.ctx.node.get_logger().info("Entered Backup State")

        if self.ctx.rover.path_history is None or len(self.ctx.rover.path_history.poses) < 1:
            self.ctx.node.get_logger().warn("Cannot backup: no path history")
            return

        path_history_poses: list[PoseStamped] = self.ctx.rover.path_history.poses
        path_history_poses.reverse()
        path_history_coordinates = np.array(
            [
                [pose_stamped.pose.position.x, pose_stamped.pose.position.y, pose_stamped.pose.position.z]
                for pose_stamped in path_history_poses
            ]
        )

        self.backtrack_traj = Trajectory(path_history_coordinates)
        self.dist_traveled = 0.0
        self.start_time = self.ctx.node.get_clock().now()

        rover_pose = self.ctx.rover.get_pose_in_map()
        if rover_pose is None:
            return
        self.prev_pos = rover_pose.translation()[0:2]

class Backup_Done(Leaf):
    def __init__(self, node, ctx):
        super().__init__(node, ctx, "Backup Done?")

    def update(self) -> Status:
        if len(self.ctx.rover.path_history.poses) == 0 or self.backtrack_traj.done() or self.dist_traveled > self.BACKUP_DIST:
            return Status.SUCCESS
        else: return Status.FAILURE

class Increment_Traj(Leaf):
    def __init__(self, node, ctx):
        super().__init__(node, ctx, "Increment Trajectory Action")

    def update(self) -> Status:
        self.backtrack_traj.increment_point()
        return Status.SUCCESS

class Drive_on_Path(Leaf):
    def __init__(self, node, ctx):
        super().__init__(node, ctx, "Drive on Path Action")

    def update(self) -> Status:
        rover_pose = self.ctx.rover.get_pose_in_map()
        if rover_pose is None:
            self.ctx.node.get_logger().warn("Rover has no pose, waiting...")
            self.ctx.rover.send_drive_command(Twist())
            return Status.RUNNING
        
        rover_position = rover_pose.translation()[0:2]
        self.dist_traveled += float(np.linalg.norm(rover_position - self.prev_pos))
        self.prev_pos = rover_position
        
        cmd_vel, arrived = self.ctx.drive.get_drive_command(
            self.backtrack_traj.get_current_point(),
            rover_pose,
            self.STOP_THRESH,
            self.DRIVE_FWD_THRESH,
            drive_back=True,
        )
        
        if arrived:
            return Status.SUCCESS
        else:
            self.ctx.rover.send_drive_command(cmd_vel)
            return Status.RUNNING


def backup(node, ctx : Context) -> py_trees.behaviour.Behaviour:

    backup_drive = py_trees.composites.Sequence(
        name="Backup Drive Sequence",
        memory=False,
        children=[
            Drive_on_Path(node, ctx),
            Increment_Traj(node, ctx),
        ]
    )
    
    success_is_running = py_trees.decorators.SuccessIsRunning(
            name="Success->Running",
            child=backup_drive,
    )

    backup_loop_selector = py_trees.composites.Selector(
                name="Backup Loop Selector",
                memory=True,
                children=[
                    Backup_Done(node,ctx),
                    success_is_running,
                ]
    )
    
    drive_sequence = py_trees.composites.Sequence(
            name="Backup Drive Sequence",
            memory=True,
            children=[
                GenerateReverseTraj(node, ctx),
                backup_loop_selector,
            ]
    )
    
    backup_selector = py_trees.composites.Selector(
        name="Backup Selector",
        memory=True,
        children=[
            NotArrivedTarget(node, ctx),
            drive_sequence,
        ]
    )

    return backup_selector
    