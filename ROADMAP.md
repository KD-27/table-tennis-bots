# Roadmap and progress

We work through the milestones in order, without fixed deadlines. This page records when each one really started and finished.

- **What each milestone needs:** [SPEC.md](SPEC.md#milestones)
- **Tasks:** [open issues](https://github.com/KD-27/table-tennis-bots/issues), grouped by [milestone](https://github.com/KD-27/table-tennis-bots/milestones)

| # | Milestone | Status | Started | Finished |
|---|---|---|---|---|
| 0 | Specs agreed | Done | 2026-12-24 | 2026-12-24 |
| 1 | Robot in FreeCAD | Done | 2026-12-24 | 2026-12-24 |
| 2 | Robots in MuJoCo | Done | 2026-12-24 | 2026-12-24 |
| 3 | Passing the ball | Done | 2026-12-24 | 2026-12-24 |
| 4 | Version 1 release | Done | 2026-12-24 | 2026-12-24 |
| 5 | Four robots that swap | Done | 2026-12-24 | 2026-12-24 |
| 6 | Chaos mode | Done | 2026-12-24 | 2026-12-24 |
| 7 | Squash | Done | 2026-12-24 | 2026-12-24 |

## How we work

1. Pick the next open issue in the current milestone.
2. Do the work on its own branch and open a pull request that closes the issue.
3. Check it against the issue's "Done when" line before merging.
4. When a milestone's issues are all closed, fill in its dates here and add a line to the log.

## Log

- **2026-12-24:** Project started. Draft specification written. Modelled the robot in FreeCAD. Milestone 1 finished. Put two robots in MuJoCo and checked the base, arm and ball against calculations. Milestone 2 finished. The robots kept the ball up from all 10 random starts, 220 passes without a drop. Milestone 3 finished. Found the limit: passes 0.8 m to the side are sometimes missed. Wrote the guide and recorded the video. Added a game with four robots and two balls, where the left robots swap places after every hit: 90 swaps without a drop or a collision. The fastest reliable swap is 1.4 s, limited by tyre grip. Released [v1.0](https://github.com/KD-27/table-tennis-bots/releases/tag/v1.0) with two robots and [v2.0](https://github.com/KD-27/table-tennis-bots/releases/tag/v2.0) with four. Milestones 4 and 5 finished. Specification approved. Milestone 0 finished. Added chaos mode: four robots in a circle, random passes and tricks, and a person attacking them. Calm play: 316 hits without a drop. Attacks showed three faults, now fixed: robots tipped over, learned bad aim from smacked balls, and played on with a twisted arm. The swap now works in 1.2 s instead of 1.4 s, because the robots lean less. Released [v3.0](https://github.com/KD-27/table-tennis-bots/releases/tag/v3.0). Milestone 6 finished. Added squash: two robots take turns hitting the ball off a wall, first to 5 points. All 10 matches had a winner, and picking shots beat hitting at random in 9 of 10. Milestone 7 finished with [v4.0](https://github.com/KD-27/table-tennis-bots/releases/tag/v4.0).
