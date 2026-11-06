# Simulation: autonomous vineyard navigation

Everything for driving the rover autonomously through the whole vineyard. It's developed
against a simulator on the laptop, because the rover, the GPS and the vineyard aren't
available right now.

```
Simulation/
  vineyard_sim/   the simulator: fake vineyard, fake rover, GPS, odometry, LiDAR, browser view
  vineyard_nav/   the navigation itself (this is what goes on the robot)
```

Both are ROS 2 packages, but all the logic is plain Python 3 (standard library only), so it
runs and is tested on a laptop without ROS.

## The plan

| Step | What | Status |
|---|---|---|
| 1 | Simulator | done |
| 2 | Record the rows, plan the route through every alley | done |
| 3 | Follow the alley using the LiDAR | done |
| 4 | Stop for obstacles in the alley | done |
| 5 | Turn at the row ends, with A* around obstacles | done |
| 6 | Mission manager: run the whole route by itself (on ROS) | done, one open issue without RTK (see vineyard_nav/README.md) |

## Quick start (laptop)

```bash
cd Simulation/vineyard_sim && python3 -m vineyard_sim.standalone          # terminal 1, then open http://localhost:8090
cd Simulation/vineyard_nav && python3 -m vineyard_nav.plan_route --from-sim --show   # terminal 2: draw the route
cd Simulation/vineyard_nav && python3 -m vineyard_nav.follow_row          # terminal 2: drive the first alley
cd Simulation/vineyard_nav && python3 -m vineyard_nav.drive_route            # terminal 2: the whole mission
```

Tests:

```bash
cd Simulation/vineyard_sim && python3 -m unittest discover test
cd Simulation/vineyard_nav && PYTHONPATH=../vineyard_sim python3 -m unittest discover test
```

Details: [vineyard_sim/README.md](vineyard_sim/README.md), [vineyard_nav/README.md](vineyard_nav/README.md).

## On the rover

The Docker container builds `~/aditya_ws/src` on the Jetson, so copy the packages in there
first (from `rover_tools/`):

```bash
scp -r Simulation/vineyard_nav fieldfriend@10.42.0.1:~/aditya_ws/src/
scp -r Simulation/vineyard_sim fieldfriend@10.42.0.1:~/aditya_ws/src/     # only to run the simulator on the Jetson
```

Then inside the container:

```bash
cd /root/aditya_ws && colcon build --packages-select vineyard_nav gps_reader && source install/setup.bash
ros2 run vineyard_nav row_recorder --ros-args -p file:=home -p end_offset:=1.5   # once: record the rows
ros2 launch vineyard_nav mission.launch.py vineyard:=home                        # then: drive them all
ros2 service call /mission/start std_srvs/srv/Trigger
```

None of the ROS nodes have been run on ROS yet (no ROS on the laptop). The logic underneath
them is tested in the simulator.

## Where we left off (2026-11-06)

Steps 1–6 are built and tested in the simulator. To pick up again:

1. **Fix the open issue:** without RTK, 1 of 3 full-vineyard runs collided and got stuck. See
   "Open issue" in [vineyard_nav/README.md](vineyard_nav/README.md).
2. **Re-run the full evaluation** (8 rows × 40 m, 5 scenarios × 3 runs).
3. **First test on ROS** in the Docker container: `sim.launch.py` + `mission.launch.py`.
4. **On the real rover:** mount the LiDAR, record the rows, run the mission.
