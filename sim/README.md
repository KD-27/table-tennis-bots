# Simulation

Robots stand 3.4 m apart in MuJoCo and keep a ball in the air between them. There are two games: two robots with one ball, and [four robots that swap places](#four-robots-that-swap). Nothing moves the ball except gravity, air drag and the bats.

![Both robots facing each other](../media/pair.png)

| File | What it does |
|---|---|
| `rally.py` | Plays the game: watch it live, or test it with `--test` |
| `swap.py` | Four robots, two balls, and the swap |
| `robots.py` | Turns orders into wheel, steering and arm motor torques |
| `ball.py` | Predicts the ball's flight, and aims |
| `build_scene.py` | Writes both scenes in `model/` from `design.py` |
| `checks.py` | Compares the physics with calculations |
| `stress.py` | Makes the game harder until it fails |

## How a pass works

1. A filter works out the ball's path from position readings, 250 a second, each off by about 2 mm.
2. The receiver predicts where the ball will fall through 0.72 m, and works out the bat angle and speed that send it back.
3. The base drives there while the arm brings the bat to that point at that moment.
4. After each hit, the robot compares the ball's path with its plan and corrects the next one.

Each pass is aimed at a random point, up to 0.3 m to either side, so the robots have to keep driving.

## Results: two robots

| 10 random starts, 22 seconds each | Result |
|---|---|
| Starts that reached 20 passes | 10 of 10 |
| Drops | 0 in 220 passes |
| Ball's distance from the bat's centre | 2.7 mm at worst |
| Where passes land, against the aim | 45 mm off on average |
| Fastest base speed | 1.3 m/s |
| Time any arm motor was at its limit | 0 |
| Robot parts touching each other | None |

### How hard can it get

Three runs of 12 seconds each, except the long rally.

| Change | Runs without a drop |
|---|---|
| One minute long | 1 of 1, 62 passes |
| Ball position off by about 10 mm | 3 of 3 |
| Ball position off by about 30 mm | 3 of 3 |
| Passes up to 0.5 m to the side | 3 of 3 |
| **Passes up to 0.8 m to the side** | **2 of 3** |
| Shoved with 60 N for 0.2 s, every 3 s | 3 of 3 |
| Shoved with 150 N for 0.2 s, every 3 s | 3 of 3 |

## Four robots that swap

![Four robots and two balls](../media/swap.webp)

Two pairs play side by side, 1.4 m apart. Both balls are hit on the same beat, every 1.2 s. After each of their hits, the two left robots pull in their bats and change places, one passing in front of the other. Each then plays the other one's ball.

| 10 random starts, 21 seconds each | Result |
|---|---|
| Starts with at least 8 swaps, no drop and no contact | 10 of 10 |
| Swaps | 90 |
| Passes | 340 |
| Time for one swap | 1.4 s, 98% done when the balls reach the other side |
| Closest the two swapping bases came, centre to centre | 0.73 m |
| Furthest a base got from its path | 79 mm |
| Fastest base speed | 2.3 m/s |
| Both balls hit within | 46 ms of each other |

**How fast can they swap?** Three tries of 8 seconds at each speed:

| Swap time | Tries without a drop or contact |
|---|---|
| 1.4 s | 3 of 3 |
| 1.2 s | 0 of 3 |
| 1.1 s, 1.0 s and 0.9 s | 0 of 3 each |

Below 1.4 s the tyres slide, so the robots leave their paths by more than 200 mm.

## Checks

| Check | Result |
|---|---|
| Ball flight against the prediction, after 0.9 s | 2.8 mm apart |
| Bounce off the floor | 0.87, set to 0.88 |
| Bounce off the bat held by the arm | 0.79, set to 0.80 |
| Base driving a circle at 0.8 m/s while turning | 43 mm/s average error |
| Bat following a figure of eight while the base drives | 1.5 mm and 1.7° at worst |
| Robot standing still | Base moves 0.02 mm |

## Limits

- The robots know their own position exactly. The ball's errors are random with no delay, which is kinder than a real camera.
- The bat feels each hit, which tells the filter to expect a new direction.
- The arm control uses the exact weights of the simulated robot. A real one would have to measure them.
- Spin does not bend the ball's flight. The robots move the bat to avoid spin.
- The bounce is the same at every speed, and its 5 ms contact is longer than a real ball's, which keeps the simulation fast.
- Motors reach their torque at once, and gears have no play.
- The robots playing a ball share one filter for it.
- The swap is planned in advance. A robot does not see the other one or steer around it.

## Run it

See the [guide](../GUIDE.md). On laptops with two graphics chips, the NVIDIA one is used for drawing. The physics runs on the processor.
