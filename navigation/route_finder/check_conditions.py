import py_trees
from py_trees.common import Status
from navigation.context import Context
from navigation.state import off_check
from navigation.behavior_tree.behavior_tree import Leaf

class HasCourse(Leaf):
    def __init__(self, node, ctx):
        super().__init__(node, ctx, "Has Course?")

    def update(self) -> Status:
        if self.ctx.course is not None:
            return Status.SUCCESS
        return Status.FAILURE

class AutonEnabled(Leaf):
    def __init__(self, node, ctx):
        super().__init__(node, ctx, "Auton Enabled?")

    def update(self) -> Status:
        off_check(self.ctx)
        if (self.ctx.course is not None):
            return Status.SUCCESS
        return Status.FAILURE

class PoseValid(Leaf):
    def __init__(self, node, ctx):
            super().__init__(node, ctx, "Pose Valid")
    
    def update(self) -> Status:
        rover_pose = self.ctx.rover.get_pose_in_map()
        if rover_pose is None:
            return Status.FAILURE
        return Status.SUCCESS

class StopRover(Leaf):
    def __init__(self, node, ctx):
            super().__init__(node, ctx, "Stop Rover")
    
    def update(self) -> Status:
        self.ctx.rover.send_drive_stop()
        return Status.SUCCESS

class WaitForPose(Leaf):
    def __init__(self, node, ctx):
            super().__init__(node, ctx, "Waiting for Pose")

    def update(self) -> Status:
        rover_pose = self.ctx.rover.get_pose_in_map()
        if rover_pose is not None:
            return Status.SUCCESS
        return Status.RUNNING

def check_conditions_tree(node, ctx : Context) -> py_trees.behaviour.Behaviour:

    check_pose_conditions = py_trees.composites.Sequence(
        name="Check Conditions (Auton-Pose Check Sequence)",
        memory=True,
        children=[
            StopRover(node, ctx),
            WaitForPose(node, ctx),
        ]
    )

    check_pose = py_trees.composites.Selector(
        name="Check Pose (Auton Sequence)",
        memory=False,
        children=[
            PoseValid(node, ctx),
            check_pose_conditions,
        ]
    )

    drive = py_trees.composites.Sequence(
        name="Check Conditions (Auton Sequence)",
        memory=False,
        children=[
            AutonEnabled(node, ctx),
            HasCourse(node,ctx),
            check_pose,
        ]
    )

    return check_conditions

