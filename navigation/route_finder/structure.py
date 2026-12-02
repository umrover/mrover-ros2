import py_trees
from py_trees.common import Status
from navigation.context import Context
from navigation.state import off_check
from navigation.behavior_tree.behavior_tree import Leaf
from navigation.route_finder.check_conditions import check_conditions_tree
from navigation.route_finder.drive import drive

class Idle(Leaf):
    def __init__(self, node, ctx):
        super().__init__(node, ctx, "Idle")

    def update(self) -> Status:
        self.ctx.rover.send_drive_stop()
        self.node.get_logger().info("Idling...", throttle_duration_sec=3)
        return Status.RUNNING

def build_tree(node, ctx : Context) -> py_trees.behaviour.Behaviour:
    """
    Constructs and returns the root node of the Behavior Tree.
    """

    run_auton_seq = py_trees.composites.Sequence(
            name="Run Auton Sequence",
            memory=False,
            children=[
                check_conditions_tree(node, ctx),
                drive(node, ctx),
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

