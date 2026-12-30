import py_trees
from py_trees.common import Status
from navigation.context import Context
from navigation.state import off_check
from navigation.behavior_tree.behavior_tree import Leaf
from navigation.route_finder.check_conditions import StopRover
from navigation.route_finder.backup import backup
from navigation.route_finder.prepare_waypoint import prepare_waypoint

class CourseComplete(Leaf):
    def __init__(self, node, ctx):
        super().__init__(node, ctx, "Course Complete?")

    def update(self) -> Status:
        if self.ctx.course.done():
            return Status.SUCCESS
        return Status.FAILURE

class HoldDone(Leaf):
    def __init__(self, node, ctx):
        super().__init__(node, ctx, "Hold Done")

    def update(self) -> Status:
        return Status.RUNNING



def drive(node, ctx : Context) -> py_trees.behaviour.Behaviour:

    drive_sequence = py_trees.composites.Sequence(
        name="Drive (Sequence)",
        memory=True,
        children=[
            backup(node, ctx),
            prepare_waypoint(node, ctx),
            #waypoint(node, ctx),
            #finish_waypoint(node,ctx),
        ]
    )

    success_is_running = py_trees.decorators.SuccessIsRunning(
        name="Success->Running",
        child=drive_sequence,
    )

    done = py_trees.composites.Sequence(
        name="Done",
        memory=False,
        children=[
            CourseComplete(node, ctx),
            StopRover(node, ctx),
            HoldDone(node, ctx),
        ]
    )

    drive = py_trees.composites.Selector(
        name="Drive (Selector)",
        memory=False,
        children=[
            done,
            success_is_running

        ]
    )

    return drive