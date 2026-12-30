import py_trees
import numpy as np
from py_trees.common import Status
from navigation.context import Context
from navigation.state import off_check
from navigation.behavior_tree.behavior_tree import Leaf
from navigation.trajectory import Trajectory

class NotArrivedAtWaypoint(Leaf):
    def __init__(self, node, ctx):
        super().__init__(node, ctx, "Not Arrived at Waypoint Check")

    def update(self) -> Status:
        if (self.ctx.env.arrived_at_waypoint):
            return Status.SUCCESS
        else:
            return Status.FAILURE

class NotGoingToArUco(Leaf):
    def __init__(self, node, ctx):
        super().__init__(node, ctx, "Not Going To ArUco Check")

    def update(self) -> Status:
        if self.ctx.course.get_approach_state(use_long_range=True) is None:
            return Status.SUCCESS
        else:
            return Status.FAILURE

class CostmapDisabled(Leaf):
    def __init__(self, node, ctx):
        super().__init__(node, ctx, "Costmap Disabled?")

    def update(self) -> Status:
        current_waypoint = self.ctx.course.current_waypoint()
        use_costmap = self.node.get_parameter("costmap.use_costmap").value or current_waypoint.enable_costmap
        if use_costmap:
            return Status.FAILURE
        else:
            return Status.SUCCESS

class DriveOnPath(Leaf):
    def __init__(self, node, ctx): 
        super().__init__(node, ctx, "Drive On Path")

    def update(self) -> Status:
        cmd_vel, arrived = self.ctx.drive.get_drive_command(
        self.ctx.course.current_waypoint_pose_in_map().translation(),
        self.ctx.rover.get_pose_in_map(),
        self.ctx.node.get_parameter("single_tag.stop_threshold").value,
        self.ctx.node.get_parameter("waypoint.drive_forward_threshold").value,
        )
        if arrived:
           return Status.SUCCESS
        else:
           self.ctx.rover.send_drive_command(cmd_vel)
           return Status.RUNNING 


class WaypointSetup(Leaf):
    def __init__(self, node, ctx):
        super().__init__(node, ctx, "Waypoint Setup")
 
    def initialise(self):
        current_waypoint = self.ctx.course.current_waypoint()
 
        self.ctx.dilate_cost(1.0)
        use_costmap = self.node.get_parameter("costmap.use_costmap").value or current_waypoint.enable_costmap
        if use_costmap:
            self.ctx.reset_dilation()
 
        # Switch the object detector to look for this waypoint's target
        self.ctx.toggle_object_detector(current_waypoint.type.val)
 
    def update(self) -> Status:
        return Status.SUCCESS

def prepare_waypoint(node, ctx : Context) -> py_trees.behaviour.Behaviour:
 
    prepare_waypoint_sequence = py_trees.composites.Sequence(
        name="Prepare Waypoint",
        memory=True,
        children=[
            ResetSpiral(node, ctx),
            WaypointSetup(node, ctx),
            WaitForObjectDetector(node, ctx),
        ]
    )
 
    return prepare_waypoint_sequence
    