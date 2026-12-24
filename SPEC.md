# Table Tennis Bots: Specification v1.0

**Status:** approved 24 December 2026. Simulation project: nothing will be built.

## Goal

Two identical wheeled robots pass a table tennis ball to each other through the air, each with a bat on a robot arm. Everything is designed in FreeCAD and tested in MuJoCo, for learning and as a demo.

## Robot

| Item | Specification |
|---|---|
| Base | Four-wheel swerve drive: every wheel steers and drives on its own |
| Base size | 490 × 490 mm, 100 mm wheels |
| Arm | 6 joints, 670 mm from shoulder to wrist |
| Tool | Table tennis bat, 150 mm blade |
| Weight | About 25 kg, estimated |

## Ball

Regulation size and weight: 40 mm, 2.7 g, with air drag.

## Milestones

| # | Milestone | Done when |
|---|---|---|
| 0 | Specs agreed | Done |
| 1 | Robot in FreeCAD | All parts modelled, watertight and not cutting into each other |
| 2 | Robots in MuJoCo | The base drives in any direction while turning, the arm follows a path, and the ball bounces and falls as calculated |
| 3 | Passing the ball | At least 20 passes in a row from each of 10 random starts, without the ball touching the floor |
| 4 | Version 1 release | Guide and demo video |
| 5 | Four robots that swap | Two pairs keep two balls up while the left robots swap places every round, from each of 10 random starts, without a drop or a collision |
| 6 | Chaos mode | Four robots pass at random and do tricks for 20 seconds from each of 10 random starts, without a drop or a collision. A person can attack them, and the effect of each attack is measured |
| 7 | Squash | Two robots take turns hitting a ball off a wall. 10 matches with random starts each end with a winner on 5 points, and a robot that picks its shots beats one that hits at random |

## Not in version 1

A table and net, cameras to find the ball, spin on the ball affecting its flight, and building the real robots.
