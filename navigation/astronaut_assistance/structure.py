# Build the tree and subtrees here

import py_trees
from py_trees import decorators
from py_trees.composites import Sequence, Selector
from navigation.astronaut_assistance import stay_leaves, give_leaves, general_leaves, follow_leaves
from navigation.behavior_tree.behavior_tree import Leaf
from navigation.astronaut_assistance.astronaut_assistance import Command




def build_follow_subtree() -> py_trees.behaviour.Behaviour:
    """
    Returns the root of the follow command subtree
    """

    follow_root: Sequence = Sequence("Follow", False)

    checkCmd: Leaf = general_leaves.CheckState("Follow State?", Command.FOLLOW)

    # Pick Recovery
    no_pick: Leaf = follow_leaves.ShouldntHavePick("Shouldn't have pick")
    have_pick: Leaf = follow_leaves.HoldingPick("Have pick")
    go_to_fetch: Leaf = general_leaves.SwapBranch("Follow pick reocvery to Fetch", Command.FOLLOW, Command.FETCH)
    pick_recovery: Selector = Selector("Pick recovery", False, [no_pick, have_pick, go_to_fetch])


    # TODO: Astronaut Recovery and last subtree

    # Astronaut Recovery
    seeingAstro: Leaf = follow_leaves.AstronautVisible()
    astro_recovery: Selector = Selector("Astronaut Recovery", False, [seeingAstro]) # TODO: Add FollowAstroGPS as second child

    # Drive subtree
    withinThres: Leaf = follow_leaves.WithinAstroThres()
    stop: Leaf = general_leaves.Stop()
    wait: Sequence = Sequence("Wait", False, [withinThres, stop])
    drive: Selector = Selector("Drive", False, [wait]) # TODO: Add DriveToAstronaut as the second child
    drive_subroot: decorators.SuccessIsRunning = decorators.SuccessIsRunning("Drive Subroot", drive)


    follow_root.add_children([checkCmd, pick_recovery, astro_recovery, drive_subroot])

    return follow_root




def build_stay_subtree() -> py_trees.behaviour.Behaviour:
    """
    Returns the root of the stay command subtree
    """

    checkCmd: Leaf = general_leaves.CheckState("Stay State?", Command.STAY)
    stop = decorators.SuccessIsRunning("Success is Running", general_leaves.Stop())
    stay_root: Sequence = Sequence("Stay", False, [checkCmd, stop])
    return stay_root


def build_give_subtree() -> py_trees.behaviour.Behaviour:
    """
    Returns the root of the give command subtree
    """

    # TODO: timeout undecided
    TIMEOUT = 10.0

    checkCmd: Leaf = general_leaves.CheckState("Give State?", Command.GIVE)

    # Drop
    stop = general_leaves.Stop()
    holdingPick = give_leaves.HoldingPick()
    dropPick = decorators.Timeout("Timeout", give_leaves.DropPick(), TIMEOUT)
    drop: Sequence = Sequence("Drop", False, [stop, holdingPick, dropPick])

    give_root: Sequence = Sequence("Give", False, [checkCmd, drop])

    return give_root


def build_aa_tree() -> py_trees.behaviour.Behaviour:
    """
    Builds the actual top level behavior tree 🚀 🚀 🚀
    """


    sync: Leaf = general_leaves.SyncBlackboard()
    run: Selector = Selector("Run", False)
    run.add_children([ # TODO: Add more subtrees later
        build_follow_subtree(),
        build_stay_subtree(),
        build_give_subtree()
    ])
    root: Sequence = Sequence("Astronaut Assistance", False, [sync, run])

    return root
