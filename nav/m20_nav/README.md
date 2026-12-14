# M20 navigation package

Use the repository root README for launch instructions. This package has the
MPPI route adapter, state/cloud bridges, velocity bridge, costmap parameters
and RViz configuration. ASA and Nav2 are built from the repository sources
under nav/asa and nav/nav2. The default local planner is MPPI in DiffDrive
mode, with 20 Hz planning and a 10 Hz RL command bridge. The basic planner
is available through local_planner_backend:=simple.

The MPPI adapter accepts the full ASA route and runs consecutive terrain
segments through separate flat and stair interfaces. Both interfaces currently
use the same `FollowPath` server and M20 RL policy. The stair interface is a
simulation fallback and does not verify stair ascent or descent. Replace
`StairController` in `scripts/se2_mppi_adapter.py` when a stair backend is ready.
`/m20_nav/local_status` reports terrain, segment index, interface, and fallback.
No behavior tree or automatic whole-route replanning is enabled. The visualized
MPPI optimal rollout on `/trajectories` is a prediction, not the travelled path.
