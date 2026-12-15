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
| 6 | Mission manager: run the whole route by itself (on ROS) | done |
| 7 | Blocked in an alley: go around with A* (asks you) or skip the alley | done |
| 8 | Broken sensors: test faults from the viewer, rover stops or drives on safely | done |
| 9 | Livox Mid-70 (70° cone) instead of a 360° LiDAR | works in the simulator; driver runs on the Jetson |
| 10 | Indoor test mode: follow two rows of chairs / one wall, A* round obstacles, web page with STOP | simulator + Jetson (motors off) |
| 11 | Vineyard navigation in the control app: record a route with GPS waypoints, then drive it | simulator (not on the Jetson yet) |

## How it works

The rover has three sensors: wheel **odometry** (how far the wheels turned), **GPS** (RTK
gives about 2 cm, plain GPS about 1–3 m), and a 2D **LiDAR** (360° distances). The navigation
uses only these, so it runs unchanged in the simulator and on the rover. The simulator also
knows where the rover *really* is, and that is how every run below is scored.

### 1. The simulator (`vineyard_sim`)

The simulator is a flat 2D vineyard. Every trunk, post, leaf cluster and obstacle is a circle,
and the trellis wire is a solid line, so the rover can't squeeze between vines. The fake sensors
have realistic flaws:

- LiDAR rays sometimes miss, and leaves are hit only some of the time.
- Odometry drifts on turns, as tyres skid by about 8%.
- GPS can be RTK fixed, RTK float, or plain, each with its own error.

It talks ROS (the same topics as the real rover) or plain HTTP, and shows a live view in the
browser.

### 2. Map the rows, plan the route

The rows are recorded once: drive to each row end and save its GPS point. From that,
`route.py` builds the alleys (the gaps between rows) and orders them in a snake pattern
(up alley 1, down alley 2, ...), so every turn is a short U-turn at the headland.

### 3. Follow the alley with the LiDAR

GPS alone isn't trusted inside the alley: the vines are what the rover must not hit. So for every
scan:

1. Keep the points to the left and right of the rover.
2. Fit **two parallel lines** to them (least squares with one shared slope). Those are the rows.
3. The line halfway between them is the alley centre.
4. **Pure pursuit** steers towards a point 1.5 m ahead on that centre line.

A few scans are kept in memory (shifted with odometry), so gaps where vines are missing don't
cause trouble.

![One LiDAR scan](images/0_lidar_scan.svg)

### 4. Obstacles in the alley

The rover watches a strip as wide as itself in front:

| Something in the strip | What the rover does |
|---|---|
| within 2.5 m | slows down |
| within 0.6 m | stops |
| clear for 2 s | drives on |

### 5. Turning at the row end (A*)

At the end of a row, the next alley is planned on a 10 cm grid with **A\***. Anything the
LiDAR sees is marked as blocked, with a safety margin, and the plan is re-done every second, so
a box in the headland is simply driven round. After the turn the rover **stops and looks**: it
lines up with the rows it sees before going in, which removes the heading error the odometry
picked up during the turn.

### 6. Knowing where it is (with or without RTK)

`localization.py` combines the sensors:

- **Odometry** moves the estimate every step.
- **RTK GPS** pulls it gently to the right place.
- **The rows** correct the sideways position and heading while the rover is between them.
- **The row ends** correct the position along the alley. When the rows stop in the scan, the
  rover is at the end of the row.
- **Plain GPS** is too noisy to steer by, so it is used only as a bound: the estimate may not
  drift more than 2 m from it.

That is why the run without RTK (picture 2) works almost as well as the one with RTK.

### 7. The mission manager

`mission.py` switches between the modes on its own: *alley → turn → alley → … → done*. If the
rover starts away from the vineyard, it first drives to the first alley with A*. `runner.py`
adds what the operator needs: start, pause, resume and stop, the e-stop, and stopping when a
sensor goes quiet.

If an alley stays blocked, the rover **asks the operator** in the viewer, or through a ROS
service:

- **Go around:** A* plans a path round the obstacle, inside the alley.
- **Skip:** turn round, leave the alley, and try it again at the end.
- **Wait:** stay put until the obstacle goes away.

### 8. What if a sensor breaks? (test faults)

The viewer has a **Test faults** panel. Pick a fault from the dropdown and it starts at once;
**All OK** repairs everything. A red bar on the map shows what's broken, and the label next to
the rover says what it is doing about it. If the rover pauses, a **Resume / retry** card
appears: repair the fault first, then click it.

| Fault | What it simulates | What the rover does |
|---|---|---|
| GPS **off** | no fix at all | drives on by the rows and odometry (warning shown) |
| GPS **float** | RTK stuck at ~30 cm | drives on; only RTK fixed is trusted |
| GPS **jump** | every fix 3 m to the side | ignores fixes > 1.5 m from the odometry + rows estimate (warning) |
| LiDAR **off** | no scans (cable, driver crash) | stops within 0.5 s, continues when scans are back |
| LiDAR **blind** | lens covered, sees nothing | "lost the rows": stops; retry when fixed |
| LiDAR **noisy** | 30 % of rays missing, 10 cm noise | drives on |
| LiDAR **half** | left half blocked (mud) | sees only one row for 2 s: pauses (turns would be blind on that side) |
| Odometry **off** | no /odom messages | stops, continues when they're back |
| Odometry **frozen** | messages, but no movement | driving 3 s with no movement: pauses (also catches stuck tracks) |
| Odometry **slip** | 40 % too far, 30 % too much turn | the rows and row ends correct it; for long, a turn can fail (it stops) |
| Motors **slow** | half the commanded speed | drives on, slower |
| Motors **pull** | one track weaker | drives on, about 30 cm off the alley centre |

Tested in `vineyard_nav/test/test_faults.py`. Every fault, whether it lasts 40 s or for good,
ended with no collisions. The GPS-jump check and the half-blind LiDAR check were added
because these tests found problems: the rover drove into the wrong alley, and it clipped an end
post while turning blind.

### 9. Livox Mid-70 instead of a 360° LiDAR

The Mid-70 is a 3D LiDAR that only looks **ahead** (a 70° cone, not all round). Switch to it in
the viewer (**LiDAR: Livox Mid-70**) or start the simulator with `--lidar mid70`. The map shows
its cone as two dashed lines.

**On the rover**, the Mid-70 driver (`livox_ros2_driver`, Livox SDK 1) publishes a 3D point
cloud. `livox_to_scan` turns it into the 2D scan the navigation uses: it keeps the points
0.15–1.2 m above the ground (trunks and canopy, not grass or ground) and keeps the nearest one
in every 0.4° direction. Set `mount_height` and `pitch_deg` to how the sensor is mounted.

```bash
ros2 run vineyard_nav livox_to_scan --ros-args -p mount_height:=0.6 -p pitch_deg:=0.0
ros2 launch vineyard_nav mission.launch.py vineyard:=home laser_x:=0.5   # laser_x: Mid-70 ahead of centre
```

What had to change, because it can't see beside or behind the rover:

| Problem with a cone | Fix (helps the 360° LiDAR too) |
|---|---|
| forgot the vines beside it, so "lost the rows" at every row end | remembers each vine until it has driven 2.5 m past it |
| starting at 20°, it locked onto the neighbouring alley | the rover is always between its two rows: other fits are rejected |
| a retry in mid-alley guessed a 26° wrong heading from one sparse scan | the row search starts from the pose estimate instead |
| hit a box in the headland: it was beside the rover, out of view | the headland map remembers 12 s instead of 3 s |
| retrying a skipped alley drove round the whole vineyard | retries it from the nearer end |
| (found on the way) a float GPS jump dragged the estimate 0.9 m | right after the rows corrected it, GPS > 2 m off is ignored |

**Results in the simulator:** whole vineyards with and without RTK, obstacles and every sensor
fault, no collisions, 6–8 cm from the alley centre (360°: about 5 cm). The whole test suite
runs with either LiDAR: `VINEYARD_LIDAR=mid70 PYTHONPATH=../vineyard_sim python3 -m unittest discover test`.

**Weaker than a 360° LiDAR:** turns take longer (about 27 s instead of 19 s), backing up is
blind, and A* sometimes offers a very tight way round a person in the middle of an alley; it
gives up safely and skips the alley. **Not known until the real rover:** how many points it
really gets at trunk height (the simulator assumes 700 per 0.1 s), the mounting, and sun and
dust. A small 2D LiDAR at the back would cover backing up.

### 10. Indoor test mode (no vineyard needed)

For testing in a room: put two rows of anything (chairs, boxes, bins) or use a wall. The rover:

- **two sides:** fits a straight line through the points on each side (least squares, the same
  as in the vineyard) and follows the line halfway between them. The width is measured.
- **one side:** if one side ends (or there is only a wall), it keeps the same distance from the
  side it still sees (0.8 m if it never saw two).
- **obstacle in the way:** slows down, stops 0.5 m in front of it, waits 3 s, then goes round
  it with A* if there is room *between the two side lines*; otherwise it stops after 30 s
  ("no way round").
- **end:** stops when the rows end, or when it sees nothing on either side.

It is controlled from a web page (`http://<rover>:8095`): a live top view of what it sees
(points, the two fitted lines, the middle line, the A* path), **START**, a big **STOP**
(also <kbd>Space</kbd>) and the speed (0.05–0.2 m/s).

Safety, on top of whatever the follower wants (`corridor.py`, CorridorRunner):

| Check | What happens |
|---|---|
| STOP on the page, Space, red e-stop on the rover | stops at once; START needed again |
| page closed, hidden, or no connection for 1 s | stops |
| no e-stop signal (Robot Brain bridge not running) | refuses to start / stops |
| no LiDAR scan or no odometry for 0.5 s | stops |
| anything within 0.35 m in front | no forward speed |
| anything beside the rover within the swing of its corners | no turning |
| always | never backwards (the Mid-70 can't see behind), never faster than 0.2 m/s |

The Mid-70 sits on one front corner and only looks ahead, so things near the other front corner
and beside the rover drop out of view before it reaches them. Everything seen within 2.5 m is
therefore remembered (up to 12 s) until the LiDAR sees *through* that spot; the stop, the front
box and the turning guard all use that memory. A* keeps the rover's **corners** clear (half its
diagonal + 5 cm), so going round needs a wide space: about **3.5–4 m between the two rows**
for a 0.7 m wide rover and a small box. In a 2.2 m corridor it stops instead.

Tested in a simulated room (`test/test_corridor.py`, 13 tests, and 48 extra runs with the LiDAR
on the front corner and in the middle): two rows, one side ending, a wall, a wall across the
end, boxes to go round, no way round, STOP, closed page, e-stop, LiDAR lost, a person stepping
in front: **no collisions**. On the Jetson Nano one scan takes about 50 ms (limit 100 ms).

**Try it on the laptop** (same page, a simulated room):

```bash
cd Simulation/vineyard_nav && PYTHONPATH=../vineyard_sim python3 -m vineyard_nav.corridor_sim --layout obstacle
```

Then open http://localhost:8095 (the rover's page) and http://localhost:8090 (the room from
above; click to drop an obstacle, Space = e-stop). Layouts: `chairs`, `one-side`, `wall`,
`obstacle`.

**On the rover:** it starts together with the robot, and it is opened from the control app:

```bash
ros2 launch /root/aditya_ws/src/fieldfriend/launch/fieldfriend.launch.py      # inside the container
```

Open the app (`http://10.42.0.1:8080`), press **🤖 Autonomous** (green = ready, red = driving,
grey = not running), then **START**. **← Manual control** stops it and goes back to the joystick.
The app's status check does not count as "page open": only the open autonomous view keeps the
rover driving. Started by hand instead (three terminals):

```bash
source /root/aditya_ws/install/setup.bash && ros2 launch /root/aditya_ws/src/fieldfriend/launch/fieldfriend.launch.py autonomy:=false
source /root/livox_ws/install/setup.bash && ros2 launch livox_ros2_driver livox_lidar_launch.py
source /root/sim_ws/install/setup.bash && ros2 launch vineyard_nav indoor.launch.py
```

The defaults are the rover as it is now: Mid-70 on the front right corner, 0.3 m ahead of the
centre and 0.3 m to the right (`laser_x:=0.3 laser_y:=-0.3`), 0.72 m high and tilted 1.2° up
(`mount_height:=0.72 pitch_deg:=-1.2`, measured from the floor in the point cloud on
2026-11-20). If the LiDAR moves, pass the new values (left of centre is positive).

### 11. Vineyard navigation in the control app (record waypoints, then drive)

The whole mission (steps 3–9) from the control app, without a vineyard file: you drive the
route once by hand and mark it with GPS waypoints, then the rover drives it by itself.

**The waypoints come in pairs: the start and the end of every alley**, in the order to drive
them. For each one the rover stands **in the middle of the alley, level with the end posts**
of the two rows. Usually the start of the next alley is at the same end as the end of the
last one (alley 1 up, alley 2 down, ...), but any order works.

```
         2 ───turn───▶ 3          6 ──▶ ...
    ║    ▲    ║        │    ║     ▲    ║
    ║  alley  ║      alley  ║   alley  ║      ║ = vine rows
    ║    1    ║        2    ║     3    ║      1, 2, 3 ... = waypoints, in the order recorded
    ║    │    ║        ▼    ║     │    ║
         1             4 ──turn─▶ 5
```

From the pairs, `recorded_route.py` makes exactly what the mission needs, so `MissionRunner`
runs unchanged (it only got a `route=` argument):

- **the route:** each alley from 2 m before its start to 2 m past its end (like the planner),
  with an A* headland turn between two alleys;
- **the rows:** halfway between two neighbouring alleys, or half an alley width beside an alley
  with no recorded neighbour (2.2 m, or the measured median). They only go into the A* map of
  the headland; in the alleys the rover follows the rows the LiDAR sees.

**How to use it** (control app, mode **Vineyard navigation**):

1. **Record.** Drive with W A S D. At the start of alley 1 stop and press **Add waypoint**: the
   GPS is averaged for 3 s while the rover stands still (if it moves, it starts again; if the
   GPS had RTK fixed in the last 2 minutes it waits up to 20 s for RTK fixed). Drive to the
   end of the alley, **Add waypoint**, on to the start of the next alley, ... **Undo** takes the
   last one back, **New** starts again. The map shows the waypoints, the estimated rows and the
   alleys as they will be driven.
2. **Save** it under a name; **Load** / **Delete** saved routes in the list below.
3. **Drive back to waypoint 1** by hand, facing down alley 1 (the page shows how far it is).
   Drive the last few metres straight: that drive gives the rover its heading, so it does not
   have to drive straight ahead blind to find it after Run navigation.
4. **Run navigation.** The rover drives the route like in the simulator: it lines up with
   alley 1 (or drives there with A* first), follows the rows, turns with A* at the ends. When
   it is blocked in an alley, the page asks: **Go around (A\*)**, **Skip this alley** or
   **Wait**.

**STOP** (or <kbd>Space</kbd>), **Manual**, choosing another mode, hiding or closing the page,
losing the page for 1 s, the e-stop, or no e-stop signal: the motors get zero at once and the
route **pauses**. **Continue route** goes on from where it is; **Start over** begins at alley 1.
While it is paused you may drive by hand with the keys. While the route runs, the page sends
nothing to the motors itself. The rover's mission clock stands still while it is paused, so
what it remembers (the obstacles beside it in the headland, how long it has been blocked)
does not age during a stop.

**No rows? (testing in a parking lot.)** Record "alleys" the same way: the start and the end
of each straight lane you want it to drive. Where the LiDAR sees no rows (or only one side, or
"rows" that end well before the recorded end, like a line of parked cars), the rover does not
stop with "lost the rows": it drives along the recorded line by GPS + odometry (0.25 m/s, pure
pursuit), with the same obstacle stop and the same *go around / skip / wait* question. The page
then shows "no rows: following the GPS line". Where real rows are in view it follows them as
before. While no rows correct the heading, straight stretches of RTK track keep correcting it
(otherwise it drifts with every turn on the spot). The "LiDAR half blind" pause only applies in
an alley where both rows were seen for 3 s. Simulated parking lot (`ParkingLotTest`: three
20 m lanes 6 m apart, parked cars beside lane 1, a person stepping into lane 2): every lane
driven, every waypoint passed within 0.11 m, at most 0.17 m off the line, no collisions.
Leave 6 m or more between lanes, so the turns have room.

**Needs RTK.** The waypoints are the map. With RTK fixed they are 2–5 cm accurate; in RTK float
they can be half a metre off (the page marks them orange: Undo and add them again once the GPS
is back to RTK). With plain GPS (1–2 m) the alleys are too far off and the rover cannot find
alley 1. Stand where the GPS is good: at the alley ends, not under the canopy.

**RTK during the run.** RTK is only required when **Run navigation** is pressed (fixed or float
in the last 10 s), so the start position is known. Outages later on are normal: in the alleys
the rows and the odometry carry it, and the lane end is reached by distance along the lane, so
a waypoint is never driven back to. After a long outage without rows the estimate can drift more
than 1.5 m; RTK fixes that far off are first taken for GPS errors (multipath), but once 10 in a
row (2 s) agree with each other, and no rows corrected the position in the last 5 s, the GPS is
believed again and the estimate blends back to it. A straight stretch of GPS track only gives a
heading if the GPS moved as far as the wheels did (a jump in between spoils it otherwise).
(Changed 15 Dec after the first parking-lot test, where the rover drove straight past waypoint 2
with poor GPS: it had been driving straight ahead to find its heading.)

Found while building it, and fixed in the mission (they also apply to the vineyard file):
continuing at the very end of an alley after a STOP reported "lost the rows" (the rows were
behind the Mid-70's view); and after a STOP of more than 12 s next to a box in the headland,
the turn had forgotten the box and touched it while turning on the spot.

Tested in the simulator (`test/test_vineyard_mode.py`, 30 tests): the route from waypoints at
any heading, averaging and the RTK wait, saving / loading / deleting, run / STOP / continue /
start over, page lost, e-stop, the web API, and whole recorded routes with the Mid-70 on the
front right corner: driven to the end, STOP at the row end, STOP next to a box in the
headland, a person in an alley and "Go around". No collisions. Also checked by hand in the
browser: recorded 3 alleys with the keys, saved, loaded, deleted, drove back, ran the route
with a box in the headland and a person in alley 3 (answered "Go around"), STOP / Space /
Manual during the run.

**Try it on the laptop** (the real control page against the simulator):

```bash
cd Simulation/vineyard_nav && PYTHONPATH=../vineyard_sim python3 -m vineyard_nav.vineyard_mode_sim
```

Open http://localhost:8080 → **Vineyard navigation** and drive with W A S D (a small stand-in
for rosbridge on port 9090 passes the keys to the simulator). http://localhost:8090 shows the
true vineyard: click to drop an obstacle, Space = e-stop. Routes are saved in
`~/.vineyard_nav_sim/routes`. Options: `--rows 6 --length 30`, `--gps single`, `--lidar 360`,
`--speed 2`.

**On the rover:** it starts with the robot (`fieldfriend.launch.py`, next to the indoor mode,
idle until **Run navigation**; `vineyard:=false` leaves it out). By hand:

```bash
source /root/sim_ws/install/setup.bash && ros2 launch vineyard_nav vineyard.launch.py             # with indoor.launch.py running
source /root/sim_ws/install/setup.bash && ros2 launch vineyard_nav vineyard.launch.py scan:=true  # alone (starts livox_to_scan)
```

API on port 8096 (`vineyard_web.py`); routes in `/root/aditya_ws/vineyard_routes/<name>.json`
(the gps_waypoints format plus which alley each point belongs to). **Not run on ROS or the
Jetson yet**: the node (`vineyard_node.py`) was only checked on the Mac with stand-in ROS
modules.

## Results (pictures from real simulator runs)

Every picture is one full run of the code the ROS node runs. Draw them again with:
`cd vineyard_nav && PYTHONPATH=../vineyard_sim python3 -m vineyard_nav.make_figures`.

**Whole vineyard, RTK GPS.** The rover drives every alley in the snake order, with LiDAR row
following in the alleys (blue) and A* turns at the ends (orange).

![Whole route](images/1_whole_route.svg)

**Plain GPS only.** The dashed line is where the rover *thought* it was. It stays on top of
the real path, because the rows and the row ends do the correcting.

![Without RTK](images/2_without_rtk.svg)

**A person in an alley and a box in the headland.** The rover stops for the person and drives
on once they walk off (dashed circle). It plans round the box during the turn.

![Obstacles](images/3_obstacles.svg)

**Blocked alley, operator clicks "Go around".** A* finds the gap next to the box (red part of
the path), and the rover carries on.

![Detour](images/4_detour.svg)

Across the full test set (8 rows × 40 m, with and without RTK, starting anywhere, people and
boxes), 15 of 15 runs finish with no collisions. The rover stays within about 5 cm of the alley
centre.

## Quick start (laptop)

```bash
cd Simulation/vineyard_sim && python3 -m vineyard_sim.standalone          # terminal 1, then open http://localhost:8090
cd Simulation/vineyard_nav && python3 -m vineyard_nav.plan_route --from-sim --show   # terminal 2: draw the route
cd Simulation/vineyard_nav && python3 -m vineyard_nav.follow_row          # terminal 2: drive the first alley
cd Simulation/vineyard_nav && python3 -m vineyard_nav.drive_route            # terminal 2: the whole mission
cd Simulation/vineyard_nav && PYTHONPATH=../vineyard_sim python3 -m vineyard_nav.vineyard_mode_sim   # alone: the control app's Vineyard navigation, http://localhost:8080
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

## Where we are (2026-11-07)

Steps 1–7 are built and tested in the simulator: full-size vineyards with and without RTK, with
people and boxes in the way, starting anywhere. Next:

1. **First test on ROS** in the Docker container: `sim.launch.py` + `mission.launch.py`. None of
   the ROS nodes have run on ROS yet.
2. **On the real rover:** mount the LiDAR (set `laser_x` to where it sits), record the rows,
   run the mission, and compare with the simulator.
