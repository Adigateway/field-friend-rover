# vineyard_nav

Autonomous driving through the whole vineyard. It's built step by step against the simulator
(`vineyard_sim`); only this package is needed on the robot.

| Step | What | Status |
|---|---|---|
| 1 | Simulator | done (`vineyard_sim`) |
| 2 | Row map + route: record the rows, plan the alley-by-alley route | done |
| 3 | Row following from the LiDAR | done |
| 4 | Obstacle stop in the alley | done |
| 5 | Headland turn with A* around obstacles | done |
| 6 | Mission manager: the whole vineyard by itself, on ROS | done |
| 7 | Blocked in an alley: go around with A\* (asks the operator), or skip the alley | done |
| 8 | **Vineyard navigation in the control app: record GPS waypoints, then drive the route** | **done in the simulator** |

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

## Step 5: the headland turn

At a row end the rover has to get into the next alley. In the open headland there are no
rows beside it to steer by, so it needs four things.

**1. Know where it is (`localization.py`).** It combines three sources:

| Source | Good at | Weak at |
|---|---|---|
| Wheel odometry | smooth, fine over short distances | drifts; tracks skid when turning on the spot (about 8 %, so 14° over a 180° turn) |
| GPS | no drift; RTK is ~2 cm in the open | under the canopy (RTK float) tens of cm off; without RTK about 1 m |
| The rows | in an alley: sideways position and heading to ~1 cm / 1° | only between the rows |

Odometry moves the estimate, and every GPS fix or row measurement nudges it a little towards
what it says. Plain (non-RTK) GPS only nudges it very gently: the rows give a centimetre
position at every row end, and a turn is only a few metres of odometry.

**2. Map the headland (`grid_planner.py`).** It uses a grid of 10 cm squares, with the vine
rows from the vineyard file plus everything the LiDAR saw in the last 3 s (posts, anchors, a
person, a tractor).

- Squares closer than 0.5 m to anything are forbidden, because the rover is 0.6 m wide and
  pivots on the spot.
- Squares up to 1 m away cost extra, so paths keep a comfortable distance.

**3. Plan with A\*.** It searches outward from the rover and always expands the square with the
lowest "cost so far + straight-line distance still to go". That finds the cheapest path
without trying everything, in about 10 ms. The zig-zag grid path is then straightened into a
few line segments.

**4. Drive it (`headland.py`).**

- Turn on the spot to face the path, then follow it with pure pursuit.
- Re-plan every second with fresh LiDAR data, or at once if something new blocks the path.
- With no path at all (someone standing on the alley entry), it waits and keeps re-planning,
  and gives up after 60 s.

**5. Line up with the new alley: "stop and look".** After a 180° turn the odometry heading can
be 10–20° off, because the tracks skid. So:

1. turn by the estimate;
2. stand still and measure the angle to the rows ahead with a fresh row detector;
3. turn by exactly that angle;
4. look again, until it's within 4°.

Measuring only while standing still keeps the detector reliable.

**Guards** (these come from failures seen in testing):

- The rows only correct the position while the rover is really between them. A tractor right
  behind a row end looked like "more row" and once turned the heading estimate 45°.
- The row end is taken from the LiDAR **or** the position (0.8 m past the row ends),
  whichever comes first.

### Results in the simulator

Alley 1 → turn → alley 2, rows of 15 m, 8 runs per scenario:

| Scenario | Completed, no contact | Turn time | Heading into the new alley |
|---|---|---|---|
| Open headland, RTK | 8/8 | 16–21 s | 3–4° |
| Box on the direct path, RTK | 8/8 | 19–24 s | 0–1° |
| Tractor in the headland, RTK | 8/8 | 17–21 s | 2–4° |
| Open headland, **no RTK** (plain GPS) | 8/8 | 16–20 s | 2–4° |
| Box on the path, **no RTK** | 8/8 | 20–32 s | 0–3° |

Live in the viewer: 3 alleys and 2 turns in one go. It waited while someone stood on the next
alley's entry, drove on once they left, and went around a box at the other end. No contact.
Odometry alone would have been 1.1 m off by the end.

Bug found along the way: the simulator's GPS kept its RTK-float drift after getting the fix
back. A real RTK fix is centimetre-accurate at once; fixed in `vineyard_sim/sensors.py`.

### Watch it (laptop)

```bash
cd Simulation/vineyard_sim && python3 -m vineyard_sim.standalone --rows 5 --length 15   # terminal 1
cd Simulation/vineyard_nav && python3 -m vineyard_nav.drive_route --alleys 3            # terminal 2
```

The viewer shows the route (green), the planned headland path (orange, labelled with the
turn state) and the rover's own position estimate (purple dot). Click in the headland to drop
obstacles in its way.

## Step 6: the mission manager (the whole vineyard by itself)

`mission.py` keeps switching between the modes until every alley of the route is done:

```
 start ──► calibrate ──► approach ─┐          (only if not already in front of alley 1)
   │                               ▼
   └─────────────────────────► ALLEY ──row end──► TURN (A*) ──lined up──► ALLEY ──► … ──► DONE
                                  │                  │
                                FAILED ◄─────────────┘        (resume = retry that step)
```

| Mode | What the rover does | Ends when |
|---|---|---|
| start | waits for a GPS position, checks if it already looks down alley 1 | decided on the first scan |
| calibrate | drives straight (stopping/turning away from anything ahead) until the GPS track gives the heading: 2 m with RTK, 6 m without | heading known |
| approach | A* to the entry of the current alley, line up with its rows | lined up |
| alley | follows the centre line, slows/stops for obstacles | row end (LiDAR, or the position is 0.8 m past the row ends) |
| turn | A* through the headland to the next alley's entry, line up with its rows | lined up |
| done | stops | |
| failed | stops: lost the rows, blocked > 60 s, no way through the headland | operator resumes (retry) |

**Self-healing.** If the rover is blocked for 4 s while still *in front of* an alley (it came out
of a turn off to one side, with an end post ahead), it goes back to `approach` and reaches the
entry again with A\*. In the headland, if its safety bubble keeps it waiting for 2 s, it backs
up 40 cm (or turns on the spot) and plans again.

**`runner.py`, the operator layer.** It's the same code in the ROS node and in the simulator
tools.

- start / pause / resume / stop.
- The **e-stop pauses**, and releasing it isn't enough: it needs an explicit resume.
- **resume after a failure** retries the failed step.
- **Zero speed** if no LiDAR scan or odometry arrived for 0.5 s.

**GPS accuracy (also changed in `aditya_ws/src/gps_reader`).** `NavSatFix` has no status for
RTK *float*, so the GPS reader now puts the typical accuracy of each fix type into the
covariance: about 2 cm (RTK fixed), 30 cm (float), 1.5 m (plain GPS). Only centimetre fixes
correct the position quickly. Float GPS right after leaving the canopy once pulled the rover
0.8 m off to the side.

### On the rover / with ROS

```bash
ros2 launch vineyard_nav mission.launch.py vineyard:=home          # /root/aditya_ws/vineyards/home.json
ros2 service call /mission/start  std_srvs/srv/Trigger
ros2 service call /mission/pause  std_srvs/srv/Trigger
ros2 service call /mission/resume std_srvs/srv/Trigger              # also: retry after a failure
ros2 service call /mission/stop   std_srvs/srv/Trigger
ros2 topic echo /mission/status                                      # JSON: state, mode, alley, events
```

It listens to `/scan`, `/odom`, `/fix` and `/emergency_stop`, and publishes `/cmd_vel`.
Launch arguments: `alleys` (0 = all), `outer` (also the outer lanes), `laser_x`, `autostart`.
To try it against the simulator on ROS instead of the rover:
`ros2 launch vineyard_sim sim.launch.py`, then the mission launch above.

### Watch the whole mission (laptop)

```bash
cd Simulation/vineyard_sim && python3 -m vineyard_sim.standalone --rows 5 --length 15   # terminal 1
cd Simulation/vineyard_nav && python3 -m vineyard_nav.drive_route                       # terminal 2
```

The current mode is written next to the rover on the map, and the terminal prints every
mode change. Space in the viewer is the e-stop: it pauses, and in this demo releasing Space
continues. Click to drop obstacles.

### Results

Full-size vineyards (8 rows × 40 m = 7 alleys, about 315 m and 19 min each), 3 runs per scenario:

| Scenario | Done, no contact, right mode sequence | Worst distance from centre |
|---|---|---|
| RTK, start in front of alley 1 | 3/3 | 5.1 cm |
| No RTK (plain GPS) | 3/3 | 5.0 cm |
| Start anywhere, any heading | 3/3 | 5.3 cm |
| People in 2 alleys + boxes in 2 headlands | 3/3 | 5.0 cm |
| People + boxes, no RTK | 3/3 | 4.9 cm |

**Fixed on 2026-11-07: the open issue without RTK.** Without RTK, 1 of 3 full runs had collided
with a guy-wire anchor, and another drifted into the neighbouring alley. The causes and fixes:

1. **Nothing measured the position *along* the alley.** The rows only give the sideways
   position and heading. Odometry drifts about 1% (0.4 m per 40 m alley), and plain GPS is a
   metre off. After 6 alleys the rover started a turn about 1 m too early.
   **Fix: the row ends are a landmark.** Near the end of an alley the LiDAR sees how far ahead
   the rows still go. The last point is the end post or the anchor up to 1.2 m beyond it, so
   the rover's along-alley position is known to within that range. The estimate is clamped
   into it before every turn (`_row_end_landmark` in `mission.py`). If one row seems more than
   1.5 m longer than the other, something (a tractor) stands there, so the shorter one is used.
2. **Plain GPS pulled the estimate while the rover was standing still.** Even "gentle" nudges
   add up to the full GPS error (1–3 m) when the rover waits 30 s or more. **Fix:** imprecise
   GPS (float or plain) now only keeps the estimate within 2 m of it, to catch gross drift.
   The accuracy comes from the rows and the row ends.

Two other ideas were tried and dropped because they made the results worse: learning the
tracks' skid factor from the turns, and matching row measurements to the nearest alley.

Live in the viewer (5 rows, 4 alleys): ALLEY 1 → TURN → ALLEY 2 → TURN → ALLEY 3 (stopped for a
person, drove on when they left) → TURN → ALLEY 4 → DONE. It went around a box in a headland,
with no contact over 80 m. Odometry alone would have been 14 m off by the end.

## Step 7: blocked in an alley: go around with A* (asks the operator)

Before this step, the rover in an alley could only stop in front of an obstacle and wait.
Now, after waiting 2 s, it runs **A\* inside the alley**: rows from the vineyard file plus
the last 3 s of LiDAR points, with tight margins (rover half width 0.3 m + 10 cm). Then it
**asks the operator**:

| A* result | Question | Answers |
|---|---|---|
| a way around was found (e.g. a branch or box near the edge) | "go around?" (the path is drawn dashed) | **Go around** · Skip this alley · Wait |
| no way around (something in the middle) | "skip this alley?" | **Skip this alley** · Wait |

- **Go around** (mode `detour`): it drives the A\* path slowly (0.15 m/s) to the centre line
  about 1.2 m behind the obstacle, lines up with the rows, and follows the alley again.
- **Skip** (mode `exit`): it turns round on the spot and follows the rows back out (row
  following plus the obstacle stop). It does the other alleys, nearest end first, and comes back
  to the skipped alley at the end. If it's still blocked then, the alley is left out and
  reported (`skipped`).
- **Wait:** it asks again after 30 s.
- If the obstacle goes away by itself while it's asking, the question is dropped and it drives on.
- While a question is open the rover never gives up: the operator decides.

`detour` setting: `ask` (default), `auto` (go around if possible, else skip, without asking),
or `off` (only wait, the step 4 behaviour).

**Answering.** In the simulator viewer, a card with buttons appears at the bottom of the map.
On ROS:

```bash
ros2 topic echo /mission/status                                   # "question": {...}
ros2 service call /mission/detour std_srvs/srv/Trigger            # go around
ros2 service call /mission/skip   std_srvs/srv/Trigger
ros2 service call /mission/wait   std_srvs/srv/Trigger
```

### Results in the simulator

The obstacle sits 7 m into alley 1, at a range of distances from the centre and sizes, on both
sides, with and without RTK (`detour='auto'`):

| Obstacle | Result |
|---|---|
| 0.30–0.45 m from the centre, radius 0.1–0.2 m (either side) | went around, 16/16, no contact |
| 0.25 m from the centre, radius 0.1 m | went around, 2/2 |
| 0.25 m from the centre, radius 0.2 m (only a few cm spare) | 1/2: once the safety bubble refused to squeeze through, so it skipped, came back, and then stopped and asked for help. No contact. |
| in the middle (no way past) | skip; done at the end once cleared, otherwise left out and reported |

Tests (`test/test_detour.py`): go around when the operator says so (both sides, also without
RTK), skip and come back, still blocked so it's left out, wait and it goes away, nobody
answers (it keeps waiting, doesn't fail), `off` (the old behaviour), and `auto`. A full
vineyard with people and boxes still finishes 7/7: it asks, then drives on when the person
leaves.

Live in the viewer: blocked at an obstacle near the edge of alley 1, the question card
appeared with the dashed A\* path. "Go around" was clicked, and 20 s later it was back on the
centre line behind the obstacle and finished the route. No contact.

**Try it.** Start `drive_route` (above) and click **near the edge** of an alley in front of the
rover (about 30–45 cm from the centre) to drop an obstacle. To see "skip", click in the
**middle** of the alley.

## Vineyard navigation mode (control app)

Record the route with the rover instead of a vineyard file: at the **start and the end of every
alley** (in the middle of the alley, level with the end posts) press **Add waypoint** in the
control app; save it; drive back to waypoint 1; **Run navigation**. The same mission runs
(`MissionRunner(spec, route=...)`), with the route and estimated rows made from the waypoint
pairs by `recorded_route.py`. Details, safety and results: [../README.md](../README.md) step 11.

```bash
PYTHONPATH=../vineyard_sim python3 -m vineyard_nav.vineyard_mode_sim     # laptop: http://localhost:8080
ros2 launch vineyard_nav vineyard.launch.py                              # rover (fieldfriend.launch.py starts it)
```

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
  localization.py  position + heading from odometry, GPS and the rows
  grid_planner.py  headland map (10 cm grid) and A*
  headland.py      the headland turn: map, plan, drive, line up with the next alley
  mission.py       the modes: start, calibrate, approach, alley, turn, detour, exit, done / failed
  runner.py        start / pause / resume / stop, e-stop, sensor timeouts (used by the ROS node)
  mission_node.py  ROS node: the whole mission on the rover
  drive_route.py   watch the whole mission in the simulator (laptop)
  recorded_route.py  route + estimated rows from recorded waypoint pairs; route files
  vineyard_mode.py   "Vineyard navigation": record / save / load / run / stop, safety checks
  vineyard_web.py    its HTTP API (port 8096) for the control app
  vineyard_node.py   ROS node for it (ros2 run vineyard_nav vineyard_mode)
  vineyard_mode_sim.py  the control app against the simulator (laptop)
  fake_rosbridge.py  stand-in for rosbridge on the laptop (keys, e-stop, battery)
launch/mission.launch.py, launch/vineyard.launch.py
  row_follower_node.py  ROS node for row following
  follow_row.py    watch the follower drive the simulator (laptop)
  evaluate.py      score the follower in the simulator, faster than real time
test/test_route.py, test/test_row_follow.py, test/test_obstacle.py, test/test_headland.py,
test/test_mission.py, test/test_detour.py, test/test_vineyard_mode.py
```

## Tests

```bash
cd Simulation/vineyard_nav && PYTHONPATH=../vineyard_sim python3 -m unittest discover test
```
