# Mingle

Mingle is Zing + Ming joined into one four-wheeled robot. Their arms lock tip to tip (squeeze bayonet) into a stiff beam, and the hips end up 712 mm apart.

- Robots: the `zing` and `ming` repos. Lock spec: `zing/docs/zing-ming-lock.md`.
- Dock sequence: both arms at q=0, Zing pads at 60 mm, Ming pads at 66 mm. Drive together (capture ±3 mm), then Ming squeezes to 60, which locks the joint. To undock, Ming opens to 66 and the robots drive apart.
- Driving joined: tank steering (one side forward, the other back). The axles are 712 mm apart, so the wheels slip sideways when turning.

## Next
1. Joined MuJoCo model: load sim/zing.xml and sim/ming.xml, place Ming yawed 180° at x=0.712 m, and weld the arm tips (equality weld) once locked.
2. Docking controller: both robots balancing, approach using the forward ToF on the yoke, alignment within ±3 mm, then lock.
3. Joined drive controller (tank turn), and a load test of the printed socket.
