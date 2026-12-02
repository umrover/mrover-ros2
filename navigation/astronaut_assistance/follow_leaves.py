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



class ShouldntHavePick(Leaf):
    bb: Client

    def __init__(self, name: str) -> None:
        super().__init__(name=name)

    def setup(self, **kwargs: typing.Any) -> None:
        self.bb = self.attach_blackboard_client()
        self.bb.register_key("/pick/should_have", Access.READ)

    def update(self) -> Status:
        return Status.SUCCESS if self.bb.pick.should_have == False else Status.FAILURE


class HoldingPick(Leaf):
    bb: Client

    def __init__(self, name: str) -> None:
        super().__init__(name=name)

    def setup(self, **kwargs: typing.Any) -> None:
        self.bb = self.attach_blackboard_client()
        self.bb.register_key("/pick/holding", Access.READ)

    def update(self) -> Status:
        return Status.SUCCESS if self.bb.pick.holdign == True else Status.FAILURE

