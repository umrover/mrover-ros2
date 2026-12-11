from py_trees.blackboard import Client
from py_trees.common import Status, Access
from navigation.behavior_tree.behavior_tree import Leaf
from navigation.astronaut_assistance.astronaut_assistance import Command
from mrover.msg import Position, Velocity
from rclpy.duration import Duration


class HoldingPick(Leaf):
    bb: Client

    def __init__(self, name: str = "Holding pick?") -> None:
        super().__init__(name=name)

    def setup(self, **kwargs) -> None:
        super().setup(**kwargs)

        self.bb = self.attach_blackboard_client()
        self.bb.register_key(key="holding", access=Access.READ)

    def update(self) -> Status:
        return Status.SUCCESS if self.bb.holding else Status.FAILURE


class DropPick(Leaf):

    def __init__(self, name: str = "Drop pick") -> None:
        super().__init__(name=name)

    def setup(self, **kwargs) -> None:
        super().setup(**kwargs)

        self.bb = self.attach_blackboard_client(namespace="pick")
        self.bb.register_key(key="holding", access=Access.READ)

    def initialise(self) -> None:
        # TODO: joint names + "top" values from arm team
        highest_position = Position()
        highest_position.names = []
        highest_position.positions = []

        self.ctx.ap_pos_publisher.publish(highest_position)


    def update(self) -> Status:
        return Status.SUCCESS if not self.bb.holding else Status.RUNNING


    def terminate(self, new_status: Status) -> None:
        # NOTE: Might need to remove if statement since we still want the arm to be in stow position regardless of why the command ended
        if self.status == Status.RUNNING and new_status in (Status.INVALID, Status.FAILURE):
            # TODO: joint names from arm team
            stow = Position()
            stow.names = []
            stow.positions = []

            self.ctx.ap_pos_publisher.publish(stow)








