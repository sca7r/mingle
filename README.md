# Mingle

Mingle is what you get when [Zing](../zing) and [Ming](../ming) lock together: two robots on two wheels become one robot on four. Alone, each carries 1.5 kg. Together they carry 7 kg.

<img src="out/demo.jpg" alt="Zing and Ming locked together, carrying a box on a net through the warehouse" width="720">

## How they lock

1. The robots face each other with their arms level. Each finds the other with its cameras, by the tag on its front.
2. Ming drives its sockets over Zing's tongues and squeezes. A pin on each tongue hooks behind the socket's edge.
3. They pull gently against each other to test the lock.
4. To separate, Ming opens its arms and both back away.

The robots tell each other 50 times a second which step they are at. The next step starts only when both have finished the last one.

All four wheels drive and steer, so Mingle goes forward, sideways and round curves, and turns on the spot.

## The browser demo

The demo shows both robots at work in a warehouse, with people walking around. There are two settings:

- **Unload the door:** six boxes arrive on a belt. The robots share them out and bring each one to its workstation.
- **Mingle:** the robots lock together and carry a 5 kg load to dispatch.

The robots drove themselves through the simulated hall; the page plays the recording. Four small windows show what the operator sees, what the cameras recognise, the planned path and the messages inside the robots.

```bash
python3 -m http.server 8080 --directory web   # then open http://localhost:8080
```

### Record a new run

This needs ROS 2 Jazzy with Nav2 and RTAB-Map, and takes about an hour. `1A` means box 1 goes to workstation A.

```bash
LIST=1A,2D,3B,4E,5C,6F PEOPLE=3 demo/run.sh unload_1
python3 demo/export.py run unload_1 "Unload the door"
cd web && npm test
```

## Try the lock

Keep `zing`, `ming` and `mingle` next to each other in one folder, and set up Python as described in Zing's README.

```bash
python sim/dock.py 15     # lock from 15 random starting positions
python sim/mingle.py      # drive as one robot
```

## Folders

| Path | Contents |
|---|---|
| `lock/` | Runs on each robot: the steps of locking and separating (`protocol.py`), where the other robot is (`fuse.py`), messages between the robots (`link.py`) |
| `sim/` | Locking and driving together in the simulator |
| `demo/` | Records the runs for the browser demo |
| `web/` | The page |
| `docs/` | [How the lock is built](docs/lock.md), [how the demo is made](docs/demo.md), [study behind the page](docs/hmi-study.md) |
| `check.sh` | Runs every test of all three repos |
