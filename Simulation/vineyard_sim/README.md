# vineyard_sim

A lightweight 2D vineyard simulator, for developing the autonomous vineyard navigation
without the robot, the GPS or the vineyard.

It stands in for the real rover on the **same topics** (`/cmd_vel`, `/odom`, `/fix`,
`/emergency_stop`, plus a LiDAR on `/scan`). Navigation nodes written against it later run on
the real Field Friend unchanged: stop the simulator, start `fieldfriend.launch.py`, done.

```
 now:     [navigation nodes] ⇄ [vineyard_sim]
 later:   [navigation nodes] ⇄ [real rover: odrive driver, gps_reader, robot_brain_bridge, LiDAR]
```

## What is simulated

| Part | Model |
|---|---|
| Vineyard | Rows from GPS A/B end points (file format below). Vines every 1.1 m (5 % missing), posts every 5.5 m, guy-wire anchors 1 m beyond each row end, trellis wires that make each row a solid wall, leaves that block the LiDAR some of the time. |
| Rover | 1.0 × 0.6 m footprint (estimate, measure the real one). Limits from the motor driver: 0.41 m/s, 1.08 rad/s, ramped; stops 0.5 s after the last command and on e-stop; stalls and counts a collision when it touches anything solid. |
| Odometry | Starts at (0, 0, 0) like the driver. ~1 % distance error, turn rate over-estimated by ~8 % (tracks skid), small drift. |
| GPS | `rtk`: 2 cm in the open, drops to RTK float (tens of cm, drifting) under the canopy, occasional lost fix. `single`: metre-level wandering error. Same `NavSatFix` status values as `gps_reader`. |
| LiDAR | 2D, 360 beams, 0.15–12 m, 1 cm noise, mounted 0.3 m in front of the centre. |

The viewer also shows the **true** GPS error and odometry drift: a real robot cannot know these,
but they are what you want to see when judging navigation code.

## Run it on a laptop (no ROS needed)

Plain Python 3, standard library only:

```bash
cd Simulation/vineyard_sim
python3 -m vineyard_sim.standalone
```

Open <http://localhost:8090>:

- **Drive:** arrow keys or WASD. **Space:** e-stop.
- **Click:** drop an obstacle. **Shift+click:** remove one. **Drag / scroll:** pan / zoom.
- Switch between RTK and plain GPS, reset the rover, show or hide the scan, GPS fixes, odometry and path.

Options: `--rows 12 --length 80 --row-spacing 2.0 --heading 30 --gps single --seed 3 --speed 4`
(`--speed` runs faster than real time). `--vineyard file.json` loads a vineyard file.

## Run it with ROS (in the `fieldfriend:humble` container)

```bash
cd /root/aditya_ws && colcon build --packages-select vineyard_sim && source install/setup.bash
ros2 launch vineyard_sim sim.launch.py            # simulator + rosbridge
```

Don't start it together with `fieldfriend.launch.py`: both would publish `/odom` and `/fix`.

- Viewer: `http://<host>:8090`
- The web app joystick (rosbridge on 9090) drives the simulated rover, because it publishes `/cmd_vel`.
- The existing `gps_waypoints` nodes work against it, for example
  `ros2 run gps_waypoints waypoint_follower --ros-args -p file:=...`.

| Topic | Type | |
|---|---|---|
| `/cmd_vel` (in) | `geometry_msgs/Twist` | |
| `/odom` | `nav_msgs/Odometry` | 20 Hz, `odom` → `base_link`, plus TF |
| `/fix` | `sensor_msgs/NavSatFix` | 5 Hz |
| `/scan` | `sensor_msgs/LaserScan` | 10 Hz, frame `laser` (static TF from `base_link`) |
| `/emergency_stop` | `std_msgs/Bool` | 5 Hz, toggled in the viewer |
| `/sim/ground_truth` | `nav_msgs/Odometry` | true pose in vineyard metres. For scoring only. |

Parameters: `vineyard` (file path), `rows`, `length`, `row_spacing`, `heading`, `gps_mode`
(`rtk` / `single`), `seed`, `http_port`, `publish_tf`, `rate`.

## Vineyard file

Only what can be measured in a real vineyard: the GPS end points of each vine row. A row
recorder on the real rover will write the same format, so a real vineyard can be loaded here.

```json
{
  "name": "demo",
  "origin": {"lat": 50.04565, "lon": 10.22114},
  "rows": [
    {"id": 1, "a": {"lat": 50.04565, "lon": 10.22114}, "b": {"lat": 50.04601, "lon": 10.22114}},
    {"id": 2, "a": {"lat": 50.04565, "lon": 10.22117}, "b": {"lat": 50.04601, "lon": 10.22117}}
  ],
  "layout": {"plant_spacing": 1.0}
}
```

`layout` is optional and overrides the defaults in `world.py` (`DEFAULT_LAYOUT`). To generate a file:

```bash
python3 -m vineyard_sim.make_vineyard --rows 10 --length 60 --heading 30 -o big.json
```

## Drawing on the map (for navigation code)

Navigation code can draw its plans on the viewer: `POST /overlay/<name>` with
`{"lines": [{"points": [[x, y], ...], "color": "route", "width": 3, "dash": [6, 5], "arrow": true}],
"points": [{"x": .., "y": .., "label": "1"}]}`. Posting `null` removes it. `GET /spec` returns
the vineyard file. `vineyard_nav.plan_route --show` uses both.

## Tests

```bash
cd Simulation/vineyard_sim && python3 -m unittest discover test
```

## Files

```
vineyard_sim/
  world.py         vineyard geometry, ray casting, collisions, canopy
  sensors.py       GPS, odometry and LiDAR models
  sim.py           rover motion and sensor timing (no ROS)
  server.py        HTTP API for the viewer
  standalone.py    run without ROS
  sim_node.py      run as a ROS 2 node
  make_vineyard.py write a vineyard file
  web/viewer.html  top-down browser view
launch/sim.launch.py
test/test_sim.py
```

## Next steps (the vineyard navigation plan)

These live in `vineyard_nav` (see its README).

1. ~~Simulator~~ (this package)
2. ~~Row map and route generator~~: vineyard file → alley-by-alley route
3. ~~Row following from the LiDAR~~ (stay centred between the vine lines)
4. ~~Obstacle stop in the row~~
5. ~~Headland turn with A* around obstacles~~
6. ~~Mission manager~~ that switches between the modes until every alley is done
