import py_trees
import numpy as np
from py_trees.common import Status
from navigation.context import Context
from navigation.state import off_check
from navigation.behavior_tree.behavior_tree import Leaf
from navigation.trajectory import Trajectory

class ResetSpiral(Leaf):
    def __init__(self, node, ctx):
        super().__init__(node, ctx, "Reset Spiral Action")

    def update(self) -> Status:
        self.spiral_traj.reset()
        return Status.SUCCESS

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


class WaitForObjectDetector(Leaf):
    def __init__(self, node, ctx):
        super().__init__(node, ctx, "Wait For Object Detector")

    def update(self) -> Status:
        if self.ctx.obj_detector_service_is_done():
            return Status.SUCCESS
        else:
            return Status.RUNNING  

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
    