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


class Idle(Leaf):
    def __init__(self, node, ctx):
        super().__init__(node, ctx, "Idle")

    def update(self) -> Status:
        self.ctx.rover.send_drive_stop()
        self.node.get_logger().info("Idling...", throttle_duration_sec=3)
        return Status.RUNNING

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

def build_tree(node, ctx : Context) -> py_trees.behaviour.Behaviour:
    """
    Constructs and returns the root node of the Behavior Tree.
    """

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

    check_conditions = py_trees.composites.Sequence(
        name="Check Conditions (Auton Sequence)",
        memory=False,
        children=[
            AutonEnabled(node, ctx),
            HasCourse(node,ctx),
            check_pose,
        ]
    )

    run_auton_seq = py_trees.composites.Sequence(
            name="Run Auton Sequence",
            memory=False,
            children=[
                check_conditions,
            ]
    )

    route_finding_sel = py_trees.composites.Selector(
        name="Route Finding Selector",
        memory=False,
        children=[
            run_auton_seq,
            Idle(node, ctx),
        ]
    )

    return route_finding_sel

