# M20 navigation package

Use the repository root README for launch instructions. This package has the
MPPI route adapter, state/cloud bridges, velocity bridge, costmap parameters
and RViz configuration. ASA and Nav2 are built from the repository sources
under nav/asa and nav/nav2. The default local planner is MPPI in DiffDrive
mode, with 20 Hz planning and a 10 Hz RL command bridge. The basic planner
is available through local_planner_backend:=simple.

Navigation is submitted via ASA and FollowPath. No behavior tree or automatic
whole-route replanning is enabled. The visualized MPPI optimal rollout on
/trajectories is a prediction, not the travelled path.
