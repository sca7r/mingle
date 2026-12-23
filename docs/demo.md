# Browser demo: Zing, Ming, Mingle in a warehouse

Hosted on GitHub Pages, like Flux: the page replays **recorded runs of the real software** (ROS 2, RTAB-Map, Nav2, MuJoCo physics). The page works out every pose from the recorded joint angles (`web/run.mjs`; `npm test` there compares it with MuJoCo's); the windows show what the software said at that moment. The page says so. A browser cannot run ROS, so live control is not possible on GitHub Pages.

## Two settings
| | 1. Unload the door | 2. Mingle with the operator |
|---|---|---|
| The operator says | "Empty the delivery at the door" | "MINGLE!" |
| What happens | 6 boxes arrive on a belt at the door. A list comes over the network: box number → workstation. The robots share the boxes out (`demo/brain.py`: whoever can be there first), carry them and report each one | Two deliveries, then the robots lock, the operator puts the net with 5 kg on, Mingle drives to dispatch and they part |
| To choose on the page | 2 or 3 different lists, each its own recording | |

In both: 3 people walk to random places. The six workstations stand clear of the driving lanes, and the lanes are one-way. The robots are not told about them; they must see them.

Boxes on the arrival table stand one behind another, not side by side: the pads need about 2 cm free on each side. Zing always takes the front one (owner, 22 Dec 2026).

## Windows (drag, minimise, double-click to reset, as in Flux)
1. **Operator's screen**: the command, the list, which robot has which box, red/green status.
2. **Visual SLAM**: camera picture with visual words, places remembered, "I know this place".
3. **Path planning and navigation**: map, planned path, what the MPC is considering, laser points, people as they appear.
4. **ROS control**: nodes that are working now, speed commands, robot states, messages between the robots.

## How it is made
1. `demo/run.sh <name>` records a run into `demo/data/<name>`: `world.py` is the hall with both robots, `brain.py` one robot's decisions. Each robot has its own SLAM and Nav2. Settings: `LIST=1A,2D,...`, `PEOPLE=3`, `SEED=1`, `MINGLE=1` for the second setting.
2. `demo/parts.py` takes the robots' visible parts and colours out of the CAD files. Only needed after a CAD change.
3. `demo/export.py scene` and `demo/export.py run <name> "<title>"` write what the page loads into `web/assets`.
4. `web/`: the page. `npm test` checks the recordings: every box delivered, no contact, poses as in MuJoCo.

The workflow in `.github/workflows/pages.yml` publishes `web/`. It starts only by hand, from the Actions tab.
