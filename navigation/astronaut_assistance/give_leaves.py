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
    TIMEOUT = 10

    def __init__(self, name: str = "Drop pick") -> None:
        super().__init__(name=name)

    def setup(self, **kwargs) -> None:
        super().setup(**kwargs)

        self.arm_pos_publisher = self.node.create_publisher(Position, "arm_pos_cmd", 10)
        self.arm_vel_publisher = self.node.create_publisher(Velocity, "arm_vel_cmd", 10)

        self.bb = self.attach_blackboard_client()
        self.bb.register_key(key="holding", access=Access.READ)

    def initialise(self) -> None:
        self.start_time = self.node.get_clock().now()
        # TODO: joint names + "top" values from arm team
        highest_position = Position()
        highest_position.names = []
        highest_position.positions = []

        self.arm_pos_publisher.publish(highest_position)

    def terminate(self, new_status: Status) -> None:
        if self.status == Status.RUNNING and new_status in (Status.INVALID, Status.FAILURE):
            # TODO: joint names from arm team
            stop_arm = Velocity()
            stop_arm.names = []
            stop_arm.velocities = []

            self.arm_vel_publisher.publish(stop_arm)

    def update(self) -> Status:
        # TODO: timeout undecided
        if self.node.get_clock().now() - self.start_time > Duration(seconds=self.TIMEOUT):
            return Status.FAILURE

        if not self.bb.holding:
            return Status.SUCCESS

        return Status.RUNNING
