# vineyard_nav

Autonomous driving through the whole vineyard. It's built step by step against the simulator
(`vineyard_sim`); only this package is needed on the robot.

| Step | What | Status |
|---|---|---|
| 1 | Simulator | done (`vineyard_sim`) |
| 2 | **Row map + route**: record the rows, plan the alley-by-alley route | **done** |
| 3 | Row following from the LiDAR | next |
| 4 | Obstacle stop in the row | |
| 5 | Headland turn with A* around obstacles | |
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
cd aditya_ws/src/vineyard_sim && python3 -m vineyard_sim.standalone              # terminal 1
cd aditya_ws/src/vineyard_nav && python3 -m vineyard_nav.plan_route --from-sim --show   # terminal 2
```

`--from-sim` takes the vineyard and the rover position from the simulator. `--show` draws the
route on the map: green for alleys with their order numbers, orange dashed for turns. Try
other vineyards with e.g. `--rows 12 --heading 30` on the simulator.

## Files

```
vineyard_nav/
  geo.py           lat/lon <-> metres
  vineyard_file.py the vineyard file format, building it from recorded ends
  route.py         the route planner (plain Python, no ROS)
  plan_route.py    command line: print / save / show a route
  row_recorder.py  ROS node: record row ends with the GPS
test/test_route.py
```

## Tests

```bash
cd aditya_ws/src/vineyard_nav && PYTHONPATH=../vineyard_sim python3 -m unittest discover test
```
