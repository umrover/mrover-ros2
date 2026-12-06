import typing
import time
import py_trees
from py_trees.common import Status, Access
from py_trees.trees import BehaviourTree
from py_trees.blackboard import Client
from rclpy.node import Node
from navigation.context import Context
from navigation.behavior_tree.behavior_tree import Leaf
from navigation.astronaut_assistance.astronaut_assistance import Command
from geometry_msgs.msg import Twist



class ShouldntHavePick(Leaf):
    bb: Client

    def __init__(self, name: str) -> None:
        super().__init__(name=name)

    def setup(self, **kwargs: typing.Any) -> None:
        self.bb = self.attach_blackboard_client(namespace="pick")
        self.bb.register_key("should_have", Access.READ)

    def update(self) -> Status:
        return Status.SUCCESS if self.bb.should_have == False else Status.FAILURE


class HoldingPick(Leaf):
    bb: Client

    def __init__(self, name: str) -> None:
        super().__init__(name=name)

    def setup(self, **kwargs: typing.Any) -> None:
        self.bb = self.attach_blackboard_client(namespace="pick")
        self.bb.register_key("holding", Access.READ)

    def update(self) -> Status:
        return Status.SUCCESS if self.bb.holding == True else Status.FAILURE


class AstronautVisible(Leaf):
    bb: Client

    def __init__(self, name: str = "Currently seeing astronaut?") -> None:
        super().__init__(name)

    def setup(self, **kwargs: typing.Any) -> None:
        self.bb = self.attach_blackboard_client(namespace="astro")
        self.bb.register_key("visible", Access.READ)

    def update(self) -> Status:
        return Status.SUCCESS if self.bb.visible == True else Status.FAILURE


class WithinAstroThres(Leaf):
    bb: Client

    def __init__(self, name: str = "Within threshold of astronaut?") -> None:
        super().__init__(name)

    def setup(self, **kwargs: typing.Any) -> None:
        self.bb = self.attach_blackboard_client(namespace="astro")
        self.bb.register_key("distance", Access.READ)
        self.bb.register_key("dist_thres", Access.READ)

    def update(self) -> Status:
        return Status.SUCCESS if self.bb.distance < self.bb.dist_thre else Status.FAILURE






