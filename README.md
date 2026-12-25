# Mingle

Mingle is what you get when [Zing](https://github.com/sca7r/Zing) and [Ming](https://github.com/sca7r/ming) lock together: two robots on two wheels become one robot on four. Alone, each carries 1.5 kg. Together they are designed for 7 kg.

**[Open the demo](https://sca7r.github.io/mingle/)** (runs in the browser, on a phone too)

<img src="out/demo.jpg" alt="Zing and Ming locked together, carrying a box over a ramp in the warehouse" width="720">

<p align="center">
  <img src="out/mingle.webp" alt="Mingle with a big box on top, standing on four wheels" width="49%">
  <img src="out/mingle_turning.webp" alt="Mingle in a turn, wheels at an angle" width="49%">
</p>

So a warehouse needs only small robots. They unload light boxes separately, and pair up when something heavy comes.

The robots are designed and simulated. They have not been built yet.

## What the demo shows

The robots work without end, on two jobs at the same time:

- **Unload the door:** boxes arrive on a belt. One robot brings them to their workstations.
- **Orders for dispatch:** a list comes over the network. Meanwhile the other robot fetches those boxes from shelves around the hall and puts them on the conveyor to dispatch.

Press **Mingle** at any time. The robots finish their boxes, meet, lock, and take a 5 kg load over the ramp to dispatch together. Then they part and go on with their work.

The page replays runs recorded in the simulator, with the same programs that are meant for the real robots. The button "Behind the scenes" shows what the operator sees, what the cameras recognise, the planned route, and the messages between the programs.

## Who is steering?

Nobody. The robots work it out themselves:

- **Who takes which box?** They ask each other by radio how long each would need. The faster one goes. No meetings.
- **Where am I?** They work it out from their cameras, laser scanner, sense of balance and wheels. The simulator knows the exact answer, but it isn't telling.
- **Which way?** Each robot plans its own route and drives around people and the other robot. Nobody warns them about the people.
- **Will it hold?** They know the moves for balancing, gripping and locking arms, but physics decides how it ends. They can fall over or drop a box, and then we record again.
- **And as Mingle?** Zing plans the route for both and Ming follows. No complaints so far.

Only the people, the belt and the list of boxes follow a script. So here it's the humans who do as they are told.

## System architecture

There is no central computer. Each robot has its own map, route and balance, and the two talk by radio.

```mermaid
flowchart TB
    OP[Operator<br/>list of boxes, or the call to mingle]
    subgraph Zing
        ZD[Decisions] --> ZN[Map and route] --> ZC[Balance and wheels]
        ZD --> ZL[Lock steps] --> ZC
    end
    subgraph Ming
        MD[Decisions] --> MN[Map and route] --> MC[Balance and wheels]
        MD --> ML[Lock steps] --> MC
    end
    OP --> ZD
    OP --> MD
    ZL <--> R[Radio<br/>who takes which box, lock status]
    ML <--> R
```

Map, route and balance come from [Zing's repo](https://github.com/sca7r/Zing#system-architecture) and are the same on both robots. This repo adds what two robots need: sharing the work, finding each other, locking, and driving as one.

## How it works

### Sharing the boxes

Each robot asks its own route planner how long it needs to the next box and sends the other that time. The one that is there first takes it, and the other one takes the job after that. If both are equally fast, a fixed rule decides. When they meet in an aisle, the robot without a box lets the other one pass.

### Finding each other

The arms have to meet within 3 mm. The map is only good to a few centimetres, so for the last metre the robots use the printed tags on each other's legs.

Each robot measures where it sees the partner's tags and sends that to the partner. Together they know two points as seen from both sides, which gives distance and angle without having to read the angle off a small tag. A Kalman filter in `lock/fuse.py` combines this with the wheel movement of both robots. Pictures and radio messages arrive late, so it sorts them by the time they were taken and calculates forward to now.

### Locking

| Step | What happens | Goes on when |
|---|---|---|
| PAIR | the robots agree to work together | both accept |
| MEET | they look for each other's tags and raise their arms | tags seen, arms level |
| ALIGN | they turn to face each other | they face each other |
| INSERT | they drive together, the tongues enter the sockets | the tongues are fully in |
| SQUEEZE | Ming closes its arms, the pins hook in | Ming's arms are closed |
| TUG | they pull against each other | the lock holds |
| MINGLE | they drive as one robot | the load has been taken off |
| RELEASE | Ming opens its arms | the arms are open |
| BACKOFF | they drive apart | there is enough room between them |

- **Both must agree.** Each robot repeats its status all the time and never asks for a reply. The next step starts only when both report the current one as done. A lost message costs a few milliseconds and can't put the robots in different steps.
- **The lock is tested before it is trusted.** The robots pull gently against each other. Only if the lock holds do they count as joined.
- **A failed try is repeated differently.** They back off, and Zing aims 5 mm to another side. The same aim would repeat the same measuring error.
- **If the radio fails** before the lock is closed, both back away. Once locked, they stay locked and stand still. While they work apart, each finishes the box it has and takes no new one until it hears the other again.
- **Strangers are ignored.** These messages move motors, so each one is signed with a key that both robots share.

[How the lock is built](docs/lock.md) shows the mechanical side.

### Driving as one

Locked, the robots stand on four wheels and no longer have to balance. The hips hold the legs, and the wheels only drive and steer.

Zing leads. It sends one movement for the middle of Mingle: forward, sideways and turning. From that, each robot calculates the direction and speed of its own two wheels, so that every wheel rolls along its own curve and none is dragged sideways. Before the wheels turn to a very different direction, Mingle stops. This lets it drive forward and sideways, take curves, and turn on the spot.

## Measured in simulation

| Test | Result |
|---|---|
| Locking from random starting positions | 200 of 200, 187 at the first try |
| Messages lost in that test | 1 in 10 |
| Turning on the spot | 232° in 4 s |

The camera and radio errors in these tests are estimates and have to be compared with the real parts. The printed sockets still need a load test.

## Try it

Clone the three repos next to each other and set up Python as described in [Zing's README](https://github.com/sca7r/Zing#try-it). Then, from the `mingle` folder:

```bash
python sim/dock.py 15     # lock from 15 random starting positions
python sim/mingle.py      # drive as one robot
```

To run the demo page on your own computer:

```bash
python3 -m http.server 8080 --directory web   # then open http://localhost:8080
```

`./check.sh` runs the tests of all three repos in about two minutes.

### Record a new run

This needs ROS 2 Jazzy with Nav2 and RTAB-Map.

```bash
demo/run.sh shift                     # about 3 hours
python3 demo/export.py run shift      # writes web/assets/shift
cd web && npm test
```

[How the demo is made](docs/demo.md) explains the steps and the other settings.

## Folders

| Path | Contents |
|---|---|
| `lock/` | Runs on each robot: the steps of locking and separating, where the other robot is, messages between the two |
| `sim/` | Locking and driving together in the simulator, and the warehouse |
| `demo/` | Records the runs for the demo page |
| `web/` | The demo page |
| `docs/` | [How the lock is built](docs/lock.md), [how the demo is made](docs/demo.md) |
