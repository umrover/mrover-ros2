import typing
import py_trees
from py_trees.common import Status, Access
from py_trees.trees import BehaviourTree
from py_trees.blackboard import Client
from rclpy.node import Node
from navigation.context import Context
from navigation.behavior_tree.behavior_tree import Leaf
from navigation.astronaut_assistance.astronaut_assistance import Command
from geometry_msgs.msg import Twist


class CheckCommand(Leaf):

    cmd: Command
    bb: Client

    def __init__(self, name: str, cmd: Command) -> None:
        super().__init__(name=name)
        self.cmd = cmd

    def setup(self, **kwargs: typing.Any) -> None:
        self.bb = self.attach_blackboard_client(namespace="nav")
        self.bb.register_key(key="current_command", access=Access.READ)

    def update(self) -> Status:
        return Status.SUCCESS if self.bb.current_command == self.cmd else Status.FAILURE


class CheckState(Leaf):

    state: Command
    bb: Client

    def __init__(self, name: str, state: Command) -> None:
        super().__init__(name=name)
        self.state = state

    def setup(self, **kwargs: typing.Any) -> None:
        self.bb = self.attach_blackboard_client(namespace="nav")
        self.bb.register_key(key="current_state", access=Access.READ)

    def update(self) -> Status:
        return Status.SUCCESS if self.bb.current_state == self.state else Status.FAILURE


class Stop(Leaf):

    def __init__(self, name: str = "Stop") -> None:
        super().__init__(name=name)

    def update(self) -> Status:
        self.ctx.rover.send_drive_command(Twist()) # TODO: check if this is the right command
        return Status.SUCCESS


class SwapBranch(Leaf):
    old: Command # The State the rover should come back to once it's done, can be None
    new: Command # The State the rover will go to execute next regardless of the command received
    bb: Client

    def __init__(self, name: str, old: Command, new: Command) -> None:
        super().__init__(name=name)
        self.old = old
        self.new = new

    def setup(self, **kwargs: typing.Any) -> None:
        self.bb = self.attach_blackboard_client(namespace="nav")
        self.bb.register_key(key="current_command", access=Access.WRITE)
        self.bb.register_key("state_on_success", Access.WRITE)
        self.bb.state_on_success = None

    def update(self) -> Status:
        self.bb.state_on_success = self.old
        self.bb.current_command = self.new
        return Status.RUNNING # Don't know if there's another Status this should return instead



class SyncBlackboard(Leaf):
    bb: Client

    def __init__(self, name: str = "Sync Blackboard") -> None:
        super().__init__(name=name)

    def setup(self, **kwargs: typing.Any) -> None:
        self.bb = self.attach_blackboard_client()
        self.bb.register_key(key="/nav/current_command", access=Access.WRITE)
        self.bb.register_key(key="/nav/current_state", access=Access.WRITE)
        self.bb.register_key(key="/pick/holding", access=Access.WRITE)
        self.bb.register_key(key="/astro/visible", access=Access.WRITE)
        self.bb.register_key(key="/astro/distance", access=Access.WRITE)

    def update(self) -> Status:
        # return Status.SUCCESS if self.bb.current_state == self.state else Status.FAILURE


