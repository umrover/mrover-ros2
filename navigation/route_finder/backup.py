import py_trees
import numpy as np
from py_trees.common import Status, Access
from navigation.context import Context
from navigation.behavior_tree.behavior_tree import Leaf
from geometry_msgs.msg import Twist, PoseStamped, Point
from navigation.trajectory import Trajectory

class NotArrivedTarget(Leaf):
    def __init__(self, node, ctx):
        super().__init__(node, ctx, "Not Arrived at Target?")

    def update(self) -> Status:
        if self.ctx.env.arrived_at_target:
            return Status.FAILURE
        else: return Status.SUCCESS

class ClearArrived(Leaf):
    def __init__(self, node, ctx):
        super().__init__(node, ctx, "Clear Arrived")

    def update(self) -> Status:
        self.ctx.env.arrived_at_target = False
        return Status.SUCCESS
        
class GenerateReverseTraj(Leaf):
    def __init__(self, node, ctx):
        super().__init__(node, ctx, "Generate Reverse Trajectory")
        self.bb = self.attach_blackboard_client(name=self.name)
        self.bb.register_key(key="backtrack_traj", access=Access.WRITE)
        self.bb.register_key(key="start_time", access=Access.WRITE)
        self.bb.register_key(key="dist_traveled", access=Access.WRITE)
        self.bb.register_key(key="prev_pos", access=Access.WRITE)

    def update(self) -> Status:
        self.ctx.node.get_logger().info("Entered Backup State")
        path_history_poses = list(reversed(self.ctx.rover.path_history.poses))
        path_history_coordinates = np.array(
            [
                [pose_stamped.pose.position.x, pose_stamped.pose.position.y, pose_stamped.pose.position.z]
                for pose_stamped in path_history_poses
            ]
        )

        self.bb.backtrack_traj = Trajectory(path_history_coordinates)
        self.bb.dist_traveled = 0.0
        self.bb.start_time = self.ctx.node.get_clock().now()

        rover_pose = self.ctx.rover.get_pose_in_map()
        self.bb.prev_pos = rover_pose.translation()[0:2]

        return Status.SUCCESS

class Backup_Done(Leaf):
    def __init__(self, node, ctx):
        super().__init__(node, ctx, "Backup Done?")
        self.bb = self.attach_blackboard_client(name=self.name)
        self.bb.register_key(key="backtrack_traj", access=Access.READ)
        self.bb.register_key(key="dist_traveled", access=Access.READ)

    def initialise(self):
        self.BACKUP_DIST = self.node.get_parameter("backup.backup_distance").value

    def update(self) -> Status:
        if len(self.ctx.rover.path_history.poses) == 0 or self.bb.backtrack_traj.done() or self.bb.dist_traveled > self.BACKUP_DIST:
            return Status.SUCCESS
        else: return Status.FAILURE

class Increment_Traj(Leaf):
    def __init__(self, node, ctx):
        super().__init__(node, ctx, "Increment Trajectory Action")
        self.bb = self.attach_blackboard_client(name=self.name)
        self.bb.register_key(key="backtrack_traj", access=Access.WRITE)

    def update(self) -> Status:
        self.bb.backtrack_traj.increment_point()
        return Status.SUCCESS

class Drive_on_Path(Leaf):
    def __init__(self, node, ctx):
        super().__init__(node, ctx, "Drive on Path Action")
        self.bb= self.attach_blackboard_client(name=self.name)
        self.bb.register_key(key="dist_traveled", access=Access.WRITE)
        self.bb.register_key(key="prev_pos", access=Access.WRITE)
        self.bb.register_key(key="backtrack_traj", access=Access.READ)

    def initialise(self):
        self.STOP_THRESH = self.node.get_parameter("backup.stop_threshold").value
        self.DRIVE_FWD_THRESH = self.node.get_parameter("backup.drive_forward_threshold").value
        self.ctx.drive.reset()

    def update(self) -> Status:
        rover_pose = self.ctx.rover.get_pose_in_map()        
        rover_position = rover_pose.translation()[0:2]
        self.bb.dist_traveled += float(np.linalg.norm(rover_position - self.bb.prev_pos))
        self.bb.prev_pos = rover_position
        
        cmd_vel, arrived = self.ctx.drive.get_drive_command(
            self.bb.backtrack_traj.get_current_point(),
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

    def terminate(self, new_status):
        if new_status == Status.INVALID:
            self.ctx.rover.send_drive_stop()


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
        memory=False,
        children=[
            Backup_Done(node,ctx),
            success_is_running,
        ]
    )
    
    drive_sequence = py_trees.composites.Sequence(
        name="Drive Sequence - Backup",
        memory=True,
        children=[
            ClearArrived(node, ctx),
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
    