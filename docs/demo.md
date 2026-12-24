# Browser demo: Zing, Ming, Mingle in a warehouse

Hosted on GitHub Pages, like Flux: the page replays **recorded runs of the real software** (ROS 2, RTAB-Map, Nav2, MuJoCo physics). The page works out every pose from the recorded joint angles (`web/run.mjs`; `npm test` there compares it with MuJoCo's); the windows show what the software said at that moment. The page says so. A browser cannot run ROS, so live control is not possible on GitHub Pages.

## The shift
One long recording, cut into rounds. In a work round both robots work at the same time, at different places: one brings a box from the door to a workstation, the other one an ordered box from a shelf to dispatch. Then both drive back to their base, which lies between the belt and dispatch. The page plays the rounds in a circle without end; when the visitor presses Mingle, the Mingle round comes after the current one, and the work then goes on where it stopped.

| | Door | Orders | Mingle |
|---|---|---|---|
| Rounds in the recording | 2 to 7 | 2 to 7 | 1 |
| Who asks | the operator | a list over the network: which box from which shelf | the operator: "MINGLE: 5 kg for dispatch" |
| What the robots do | Boxes 1 to 6 from the belt to workstations A to F | Boxes 7 to 12 from the shelves to the conveyor at dispatch | Meet, lock, take the net with 5 kg from the operator, drive over the ramp to dispatch, and part |
| What the workers do | Empty the workstation of the round before | Fill the shelf for the next round | Their own work |

Who does which job the robots settle themselves (`demo/brain.py`: whoever is nearer to the first box of the round takes it). The two jobs of a round were chosen so that they take about the same time; `demo/check_crew.py` prints how long each robot is without work, and `npm test` fails above 12 %.

A round ends when robots, workers and operator are back in their places with empty hands, so any round can follow any other. A robot does not stop at exactly the same spot every time; the page starts it where it stood and leads it back to its recorded way over the first 1.6 m. A wrong angle goes earlier, while the robot turns on the spot, so it never drives sideways (`Run.join` in `web/run.mjs`).

4 workers (`Crew` in `demo/world.py`) also take cartons from racks and pallets, carry them to other places and count stock, all over the hall except in the robots' work areas. They keep to the right and turn to another job when a robot is in the way. `demo/check_crew.py` runs the workers with two stand-in robots through the shift in a minute and fails if anybody blocks anybody for good. The six workstations stand clear of the driving lanes, and the lanes are one-way. The robots are not told about the workers; they must see them.

Boxes on the arrival table stand one behind another, not side by side: the pads need about 2 cm free on each side. Zing always takes the front one (owner, 22 Dec 2026).

## What the visitor can do
- **Look:** a list with Zing, Ming and Whole hall. A click on a robot follows it. Dragging or zooming keeps following, from the visitor's own angle (`stay` in `web/main.mjs`).
- **Walk:** W A S D or the arrow keys, on a computer.
- **Pause, a line for the time, and Mingle.** Driving plays 4 times and handling 2 times as fast.
- **Behind the scenes:** one panel with four pages. Jobs: the operator's screen, what is being done now and how far it is. Camera: picture with visual words, places remembered. Route: map, planned path, laser points. Software: nodes that are working, speed commands, radio messages.

Kept simple on purpose (owner, 24 Dec 2026): no technical terms on buttons, one place for each thing.

## How it is made
1. `demo/run.sh shift` records the shift into `demo/data/shift` (about 3 hours): `world.py` is the hall with both robots, `brain.py` one robot's decisions. Each robot has its own SLAM and Nav2. Settings: `ROUNDS="1A,7S2;8S6,2D;M"` records only these rounds, `PEOPLE=4`, `SEED=1`. `AFTER=shift_1 demo/run.sh shift` goes on after the last finished round of a recording that broke off, here `shift_1`; the export joins the two. The shift on the page was recorded in two parts this way, rounds 1 to 4 and 5 to 7. Two things in it were corrected afterwards: the workers' first steps in each part, which began up to 3 s before the round, and 55 s of Zing's laser points in round 4, computed again from the recorded hall because the file was cut off.
2. `demo/parts.py` takes the robots' visible parts and colours out of the CAD files. Only needed after a CAD change.
3. `demo/export.py scene` and `demo/export.py run shift` write what the page loads into `web/assets`.
4. `web/`: the page. `npm test` checks the recording: every box delivered, no contact, poses as in MuJoCo, nothing jumps between rounds.

The workflow in `.github/workflows/pages.yml` publishes `web/`. It starts only by hand, from the Actions tab.
