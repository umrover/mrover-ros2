# Build the tree and subtrees here

import py_trees
from py_trees import decorators
from py_trees.composites import Sequence, Selector
from navigation.astronaut_assistance import stay_leaves, general_leaves, follow_leaves
from navigation.behavior_tree.behavior_tree import Leaf
from navigation.astronaut_assistance.astronaut_assistance import Command



def build_stay_subtree() -> py_trees.behaviour.Behaviour:
    """
    Returns the root of the stay command subtree
    """

    checkCmd: Leaf = general_leaves.CheckState("Stay State?", Command.STAY)
    stop = decorators.SuccessIsRunning("Success is Running", general_leaves.Stop("Stop"))
    stay_root: Sequence = Sequence("Stay", False, [checkCmd, stop])
    return stay_root


def build_follow_subtree() -> py_trees.behaviour.Behaviour:
    """
    Returns the root of the follow command subtree
    """

    follow_root: Sequence = Sequence("Follow", False)

    checkCmd: Leaf = general_leaves.CheckState("Follow State?", Command.FOLLOW)

    # Recovery
    no_pick: Leaf = follow_leaves.ShouldntHavePick("Shouldn't have pick")
    have_pick: Leaf = follow_leaves.HoldingPick("Have pick")
    go_to_fetch: Leaf = general_leaves.SwapBranch("Follow pick reocvery to Fetch", Command.FOLLOW, Command.FETCH)
    pick_recovery: Selector = Selector("Pick recovery", False, [no_pick, have_pick, go_to_fetch])


    # TODO Astronaut Recovery and last subtree
    return follow_root
