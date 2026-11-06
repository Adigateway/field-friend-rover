# vineyard_nav

Autonomous driving through the whole vineyard. It's built step by step against the simulator
(`vineyard_sim`); only this package is needed on the robot.

| Step | What | Status |
|---|---|---|
| 1 | Simulator | done (`vineyard_sim`) |
| 2 | Row map + route: record the rows, plan the alley-by-alley route | done |
| 3 | Row following from the LiDAR | done |
| 4 | **Obstacle stop in the alley** | **done** |
| 5 | Headland turn with A* around obstacles | next |
| 6 | Mission manager (switches modes until every alley is done) | |

## Step 2: the route

The rover drives in the **alleys** (the gaps between two vine rows), never on a row. With
N rows there are N−1 alleys. The planner visits them like mowing a lawn:

```
 alley 1 A→B, turn at the B end, alley 2 B→A, turn at the A end, alley 3 A→B, ...

      B ┌──┐  ┌──┐  ┌──end
        │  │  │  │  │
        │↑ │↓ │↑ │↓ │↑         │ = vine row,  arrows = alleys
        │  │  │  │  │
  start─┘  └──┘  └──┘     A
```

- Each alley is driven from an **entry** to an **exit** point 2 m outside the row ends
  (`headland_offset`), so the rover is clear of the end posts and guy-wire anchors before it turns.
- Rows can be recorded in any order and from either end. The planner flips them to one
  direction and sorts them from left to right.
- Alleys narrower than 1.4 m (`min_alley_width`) are skipped with a warning.
- If staggered rows end at different places, the further-out end is used.
- With a rover position it starts at the nearest corner (and adds an "approach" leg).
- `--outer` also drives the lanes outside the first and last row, so the outer rows get
  inspected from both sides.
- Turn legs only have their two end points so far. Step 5 replaces them with an A* path.

### 1. Record the vineyard (on the rover, once)

```bash
ros2 run vineyard_nav row_recorder --ros-args -p file:=home -p end_offset:=1.5
```

For every row, park the rover **in line with the row**, just outside the end post (beyond the
anchor), wait a few seconds, then:

```bash
ros2 service call /rows/save std_srvs/srv/Trigger    # 1st call: end A, 2nd call: end B
ros2 service call /rows/undo std_srvs/srv/Trigger    # take back the last end
```

- `end_offset` is how far beyond the end posts you parked; both ends are moved in by that much.
- Being in line with the row (sideways accuracy) matters most. An error along the row only
  shifts where turning starts.
- The recorder warns if the fix isn't RTK.
- The file is `/root/aditya_ws/vineyards/home.json`, the same format the simulator loads.

### 2. Plan the route

```bash
ros2 run vineyard_nav plan_route home -o /root/aditya_ws/vineyards/home_route.json
```

It prints every leg (alley, direction, length), the total distance and an estimated time,
and saves the route with every point in both local metres and GPS lat/lon.

### Try it in the simulator (laptop, no ROS)

```bash
cd Simulation/vineyard_sim && python3 -m vineyard_sim.standalone              # terminal 1
cd Simulation/vineyard_nav && python3 -m vineyard_nav.plan_route --from-sim --show   # terminal 2
```

`--from-sim` takes the vineyard and the rover position from the simulator. `--show` draws the
route on the map: green for alleys with their order numbers, orange dashed for turns. Try
other vineyards with e.g. `--rows 12 --heading 30` on the simulator.

## Step 3: row following

Inside an alley the rover steers by the vines, not the GPS: under the canopy RTK drops to
"float" and can be tens of centimetres off, which is a lot in a 2.2 m alley.

**1. Find the two rows (`row_detect.py`).** In the rover's frame (x forward, y left) the
two rows are two parallel lines, `y = m·x + c_left` and `y = m·x + c_right`.

- The shared slope `m` is the heading error, and the middle line is the alley centre.
- Each scan point is given to the nearer of last scan's lines. Points far from both (deep
  leaves, obstacles, the next alley's rows) are ignored.
- Both lines are then fitted at once by least squares with one shared slope, and this
  repeats 3 times.
- With only one row visible (missing vines), the other is assumed `alley_width` away.
- On the very first scan it searches headings of ±30° and the full alley width for the
  best-supported pair of lines, so a crooked start works.

**2. Remember the last 2 s of points (`row_follow.py`).** The points are moved along with
the odometry. In a sparse row a single scan may only catch a handful of trunks, and this
keeps every trunk seen counting while it's nearby.

**3. Steer with pure pursuit.** Aim at the point on the centre line 1.5 m ahead (`lookahead`)
and drive the arc through it.

- It slows down when well off-centre, and slows to 60% with only one row seen.
- It stops at the **row end** (no row points ahead of the rover any more), or when it has
  seen no rows for 1.5 s (**lost**).

### Results in the simulator (`evaluate.py`)

10 alleys of 40 m each per scenario, random row direction, 0.3 m/s. "Max" is the largest
distance from the true alley centre, measured by the simulator.

| Scenario | Reached the end, no contact | Max | RMS |
|---|---|---|---|
| Normal vineyard, straight start | 10/10 | 4.6 cm | 1.4 cm |
| Start 40 cm off-centre, 12° crooked, 25 leaves/m | 10/10 | 11.7 cm | 1.6 cm |
| Start 50 cm off-centre, −20°, 30% vines missing | 10/10 | 14.0 cm | 1.9 cm |
| 50% vines missing, no leaves | 10/10 | 2.6 cm | 0.6 cm |

The max errors with crooked starts come from the first metres while it straightens out.

```bash
cd Simulation/vineyard_nav
PYTHONPATH=../vineyard_sim python3 -m vineyard_nav.evaluate --runs 10 --offset 0.4 --angle 12 --missing 0.3
```

### Watch it live (laptop)

```bash
cd Simulation/vineyard_sim && python3 -m vineyard_sim.standalone     # terminal 1
cd Simulation/vineyard_nav && python3 -m vineyard_nav.follow_row     # terminal 2
```

The viewer shows the fitted row lines (green), the alley centre (dashed) and the pursuit
point (orange, labelled with the state). Drive the rover crooked with the arrow keys before
starting to see it recover.

### On the rover / with ROS

```bash
ros2 run vineyard_nav row_follower --ros-args -p laser_x:=0.3
ros2 service call /row_follower/start std_srvs/srv/Trigger
```

- It listens to `/scan`, `/odom` and `/emergency_stop`, publishes `/cmd_vel` while running,
  and reports `/row_follower/status` (JSON: state, offset, heading, obstacle distance, ...).
- Obstacle settings: `stop_distance` (0.6 m), `half_width` (0.4 m), `give_up_after` (60 s).
- `laser_x` is how far ahead of the rover centre the LiDAR is mounted. It assumes the LiDAR's
  0° points forward; if the real mount is rotated, that needs adding.

## Step 4: stopping for obstacles

The row lines from step 3 show exactly where the alley is, so the rover's **path** is a
known strip. It's as wide as the rover plus 10 cm on each side (`half_width` 0.4 m), and runs
along the alley centre in front of the rover. If the rover is off-centre, the strip also
covers straight ahead of it. Any LiDAR point inside the strip is something in the way. The
vines and leaves are outside it, so they never count.

```
 row ·  ·  ·  ·  ·  ·  ·  ·  ·  ·  ·  ·
           ┌──────────┬──────────────────┐
   rover ▶ │stop 0.6 m│ slow  up to 2.5 m│
           └──────────┴──────────────────┘
 row ·  ·  ·  ·  ·  ·  ·  ·  ·  ·  ·  ·
```

- **Slow zone** (up to 2.5 m ahead of the front): it slows down the closer the obstacle is,
  down to 30% speed.
- **Stop zone** (0.6 m ahead of the front): it stops (state `blocked`) and waits.
- When the stop zone has been empty for 2 s (a person walked away, a box was moved), it
  drives on by itself.
- After 60 s blocked (`give_up_after`) it gives up for good (state `stuck`). A person has
  to help, or later the mission manager decides what to do.
- It reacts only when the obstacle is in **2 scans in a row**, so one noisy reading can't stop it.
- It uses the **current scan only**, not the 2 s memory, so a person who has walked off isn't
  remembered.

### Results in the simulator

| Test | Result |
|---|---|
| Box in the middle of the alley | stops 0.1–0.9 m before it, no contact; drives on when removed |
| Box 0.4 m to the side (still in the rover's way) | stops, no contact |
| Small thing near the vines, clear of the rover | drives past without stopping |
| Box never removed | gives up (`stuck`), no contact |
| The 50 step-3 runs (leafy, sparse, crooked starts, leaves 0.5 m into the alley) | **0 false stops**, all 50 reach the row end |

**Limitation:** a 2D LiDAR only sees at its own height. Something lower (a branch on the
ground) or higher (a hanging cane) is invisible to it. The RealSense could check that later.

Watch it: start `follow_row` (above) and click in the alley in front of the rover to drop an
obstacle. The red box is the stop zone, the orange dashed one the slow zone, and red dots are
what it takes for an obstacle. Shift+click removes the obstacle and the rover drives on.

## Files

```
vineyard_nav/
  geo.py           lat/lon <-> metres
  vineyard_file.py the vineyard file format, building it from recorded ends
  route.py         the route planner (plain Python, no ROS)
  plan_route.py    command line: print / save / show a route
  row_recorder.py  ROS node: record row ends with the GPS
  row_detect.py    LiDAR scan -> the two row lines (offset, heading)
  row_follow.py    pure pursuit along the alley centre, row end / lost / blocked detection
  obstacle.py      obstacle in the rover's path: slow down, stop, wait, give up
  row_follower_node.py  ROS node for row following
  follow_row.py    watch the follower drive the simulator (laptop)
  evaluate.py      score the follower in the simulator, faster than real time
test/test_route.py, test/test_row_follow.py, test/test_obstacle.py
```

## Tests

```bash
cd Simulation/vineyard_nav && PYTHONPATH=../vineyard_sim python3 -m unittest discover test
```
