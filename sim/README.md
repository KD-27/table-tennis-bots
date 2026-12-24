# Simulation

Robots in MuJoCo keep table tennis balls in the air between them. There are four games: two robots with one ball, [four robots that swap places](#four-robots-that-swap), [chaos mode](#chaos-mode), and [squash](#squash) between two robots and a wall. Nothing moves the ball except gravity, air drag and the bats, the floor and the wall.

![Both robots facing each other](../media/pair.png)

| File | What it does |
|---|---|
| `rally.py` | Plays the game: watch it live, or test it with `--test` |
| `swap.py` | Four robots, two balls, and the swap |
| `chaos.py` | Chaos mode: random passes, tricks and attacks |
| `squash.py` | Squash: rules, score, and how a robot picks its shots |
| `court.py` | Predicts the ball off the wall and the floor, with its spin |
| `window.py` | Draws chaos mode and squash, with the score |
| `robots.py` | Turns orders into wheel, steering and arm motor torques |
| `ball.py` | Predicts the ball's flight, and aims |
| `build_scene.py` | Writes the scenes in `model/` from `design.py` |
| `checks.py` | Compares the physics with calculations |
| `stress.py` | Makes the game harder until it fails |

## How a pass works

1. A filter works out the ball's path from position readings, 250 a second, each off by about 2 mm.
2. The receiver predicts where the ball will fall to hitting height (0.72 m with two robots, 0.52 m with four), and works out the bat angle and speed that send it back.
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
| Closest the two swapping bases came, centre to centre | 0.74 m |
| Furthest a base got from its path | 47 mm |
| Fastest base speed | 2.2 m/s |
| Most a robot leaned | 6.6° |
| Both balls hit within | 46 ms of each other |

**How fast can they swap?** Three tries of 8 seconds at each speed:

| Swap time | Tries without a drop or contact |
|---|---|
| 1.4 s | 3 of 3 |
| 1.2 s | 3 of 3 |
| 1.1 s, 1.0 s and 0.9 s | 0 of 3 each |

Below 1.2 s the robots leave their paths by more than 200 mm and tip over.

These numbers are better than in the v2.0 release. There the robots leaned up to 18° in a swap, which was not measured at the time. Now they hit the ball lower and slow the bat down more gently.

## Chaos mode

![Chaos mode](../media/chaos.webp)

Four robots stand in a circle, 3.5 m across. Every hit goes to a random robot. In between, they spin, hit high lobs, keep the ball for themselves, and swap places with any other robot. Nothing is scripted: another seed gives another game. If a ball drops, a new one is thrown in after a second.

Each ball is booked two hits ahead, so a robot has at least 1.15 s between two balls. Tricks go in the gaps.

| Calm play, 10 random starts, 20 seconds each | Result |
|---|---|
| Starts with no drop and no contact | 10 of 10 |
| Hits | 316 |
| Swaps, spins, lobs, kept balls | 31, 10, 39, 28 |
| Most a robot leaned | 8.2° |
| Ball's distance from the bat's centre | 8.9 mm at worst |

### You are the villain

| Attack, 3 games each | Drops | Falls |
|---|---|---|
| Shove a robot: 450 N for 0.2 s, every 4 s | 0 | 1 |
| Wind: 3 m/s for 2 s, every 4 s | 1 | 2 |
| Smack a ball: 2.2 m/s sideways, every 4 s | 5 | 0 |
| An extra ball every 4 s, up to four balls | 0 | 0 |
| **A random attack every second, for 10 s** | **10** | **2** |
| After those attacks stop, from 3 s later | 0 | 0 |

The first four rows are games of 12 seconds, the last two are the same three games of 20 seconds. Under wind or constant attack, robots sometimes also bump into each other.

What helps them survive:

- **Balance:** a robot that starts to tip drives the way it leans.
- **Saves:** a ball knocked off course goes to whichever robot can reach it.
- **Learning only from their own mistakes:** a ball that was smacked does not change their aim.
- **Untwisting:** an arm that got twisted in a lunge turns back to its ready pose.

A robot that falls over is stood up again after 1.5 s by the program, not by itself.

## Squash

![Squash](../media/squash.webp)

Two robots, one wall, first to 5 points. They take turns, and each tries to make the other one miss.

**Rules:** the ball must reach the wall between the two red lines, then land inside the white lines, past the short line. It may bounce once before the other robot hits it. The winner of a point serves. If the robots bump into each other, or the ball hits the robot that is not playing, the point is played again.

**How a robot picks a shot:** it imagines 315 shots from where it will meet the ball. For each it works out the bounces off the wall and floor, drops the ones that are not safe or that its arm cannot play, and works out how much time the other robot would have to get there. It plays the shot that leaves the least time. A serve has to be easy to return.

| 10 matches, random starts | Result |
|---|---|
| Matches with a winner on 5 points | 10 of 10, in 47 to 94 seconds |
| Hits per rally | 4.8 on average, 16 at most |
| Rallies won because the other robot could not reach the ball, or the ball hit it | 58 of 82 |
| Rallies lost by a bad shot | 16 of 82 |
| Rallies played again | 8 of 82, 7 of them because the robots bumped into each other |
| Falls | 2 |

Against a robot that hits its safe shots at random, the one that picks its shots won 9 of 10 matches, 49 points to 17.

- The short line is there because a soft shot that drops right at the wall could not be returned.
- There is one wall only. A real court has four.
- The ball is thrown to the server from the front.

## Checks

| Check | Result |
|---|---|
| Ball flight against the prediction, after 0.9 s | 2.8 mm apart |
| Bounce off the floor | 0.87, set to 0.88 |
| Bounce off the bat held by the arm | 0.79, set to 0.80 |
| Ball off the squash wall, where it lands | 33 mm from the prediction at worst |
| Base driving a circle at 0.8 m/s while turning | 43 mm/s average error |
| Bat following a figure of eight while the base drives | 1.5 mm and 1.7° at worst |
| Robot standing still | Base moves 0.02 mm |

## Limits

- The robots know their own position exactly. The ball's errors are random with no delay, which is kinder than a real camera.
- The bat feels each hit, which tells the filter to expect a new direction.
- The arm control uses the exact weights of the simulated robot. A real one would have to measure them.
- Spin does not bend the ball's flight, but in squash it does change the bounces. The robots move the bat to avoid spin.
- The bounce is the same at every speed, and its 5 ms contact is longer than a real ball's, which keeps the simulation fast.
- Motors reach their torque at once, and gears have no play.
- The robots playing a ball share one filter for it.
- The swap is planned in advance. A robot does not see the other one or steer around it. In chaos mode robots do keep away from each other, using exact positions.
- In chaos mode the wind moves the balls but not the robots.

## Run it

See the [guide](../GUIDE.md). On laptops with two graphics chips, the NVIDIA one is used for drawing. The physics runs on the processor.
