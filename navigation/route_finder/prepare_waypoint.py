import py_trees
import numpy as np
from py_trees.common import Status
from navigation.context import Context
from navigation.state import off_check
from navigation.behavior_tree.behavior_tree import Leaf
from geometry_msgs.msg import Twist, PoseStamped, Point
from navigation.trajectory import Trajectory

class ResetSpiral(Leaf):
    def __init__(self, node, ctx):
        super().__init__(node, ctx, "Reset Spiral Action")

    def update(self) -> Status:
        self.spiral_traj.reset()
        return Status.SUCCESS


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
    