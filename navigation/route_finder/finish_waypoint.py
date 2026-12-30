import py_trees
import numpy as np
from py_trees.common import Status
from rclpy.duration import Duration
from navigation.coordinate_utils import d_calc
from navigation.state import off_check
from navigation.behavior_tree.behavior_tree import Leaf
from navigation.trajectory import Trajectory
from navigation.context import Context

class StopAndLogArrival(Leaf):
    def __init__(self, node, ctx):
            super().__init__(node, ctx, "Stop and Log Arrival")
    
    def update(self) -> Status:
        self.ctx.rover.send_drive_stop()
        self.ctx.node.get_logger().info("Arrived at waypoint")
        return Status.SUCCESS

class ClearAndAdvance(Leaf):
    def __init__(self, node, ctx):
         super().__init__(node, ctx, "Clear State and Advance Waypoint")
    
    def update(self) -> Status:
        self.ctx.env.arrived_at_waypoint = False
        self.ctx.course.increment_waypoint()
        return Status.SUCCESS


             


def finish_waypoint(node, ctx : Context) -> py_trees.behaviour.Behaviour:
 
    finish_waypoint_sequence = py_trees.composites.Sequence(
        name="Finish Waypoint",
        memory=True,
        children=[
            StopAndLogArrival(node, ctx),
            ClearAndAdvance(node, ctx),
        ]
    )
 
    return finish_waypoint_sequence