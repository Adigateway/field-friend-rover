# Field Friend Rover

Software and notes for running a **Zauberzeug Field Friend (FF3)** tracked robot with ROS 2. The long-term goal is autonomous vineyard work: GPS waypoints, row following with a RealSense D435i, and Esca disease detection.

This builds on the thesis of S. Kodela (THWS, 2026). It fixes the motor setup, moves everything onto the Jetson Nano inside the Zauberzeug Robot Brain, and adds e-stop support, odometry, GPS waypoint driving and live diagnostics in the web app.

## What works

- **Driving from the web app** (phone or laptop), with battery level and e-stop status.
- **Both motors** calibrated: Hall sensors, 67 pole pairs, 20 A current limit.
- **E-stop buttons**, read from the Robot Brain. Pressing one stops the motors.
- **Odometry** from the Hall sensors, with the wheel radius calibrated by driving.
- **GPS waypoints:** record points by driving there, then drive through them automatically. Tested with 5 waypoints in a line.
- **Live motor and sensor plots** in the browser, with CSV export.

## Hardware

| Part | Details |
|---|---|
| Computer | Jetson Nano inside the Zauberzeug Robot Brain, ROS 2 Humble in Docker |
| Motor driver | ODESC 3.6 (ODrive v3.6 clone, firmware 0.5.1) over USB |
| Motors | Hall-sensor hub motors in the track sprockets, 67 pole pairs |
| Robot Brain | ESP32 running Zauberzeug's Lizard, connected to the Jetson by UART (`/dev/ttyTHS1`) |
| GPS | Septentrio receiver over USB |
| Power | 24 V LiFePO4 battery. The Jetson is powered through the Robot Brain. |

## Where everything is

```
aditya_ws/
  src/
    odrive_motor_control/   motor driver: /cmd_vel → ODrive, /odom, /battery, plot data
    robot_brain_bridge/     reads the Robot Brain (ESP32), publishes /emergency_stop
    gps_reader/             Septentrio GPS → /fix
    gps_waypoints/          waypoint_recorder and waypoint_follower (autonomous GPS driving)
    camera_node/            USB camera → compressed image for the app
    wifi_monitor/           WiFi status for the app
    fieldfriend/launch/     fieldfriend.launch.py starts everything
  docker/                   Dockerfile and create_container.sh (image fieldfriend:humble)
Simulation/                 autonomous vineyard navigation (see Simulation/README.md):
    vineyard_sim/             2D vineyard simulator (fake rover, GPS, odometry, LiDAR) + browser view
    vineyard_nav/             navigation: row recorder, route planner, row following, ...
app_web_build/              the web app, served on port 8080:
    index.html                control page: keyboard driving, LiDAR view, Autonomous (indoor)
                              and Vineyard navigation modes (flutter.html = the old Flutter app)
    plot.html                 live motor plot (speed and current per track)
    sensors.html              live sensor readings with noise statistics
field_tests/                logs, waypoints and recorded CSVs from test runs
docs/images/                graphs used in this README
documentation.docx          full project notes: findings, evidence, decisions, log
odrive_backup_2026-10-21.json            ODrive settings backup
robot_brain_lizard_config_2026-10-23.txt original Lizard program on the ESP32 (unchanged)
fieldfriend_control_app_source.tgz       source of the web app (from the previous thesis)
collect_info.sh             prints system / USB / network info for debugging
```

## How to run

**1. Connect.** Indoors over Tailscale (`100.120.92.74`). Outdoors, join the robot's own WiFi `FieldFriend` and use `10.42.0.1`.

```bash
ssh fieldfriend@10.42.0.1
docker start aditya_ff
docker exec -it aditya_ff bash
```

**2. Start the robot** (inside the container):

```bash
ros2 launch /root/aditya_ws/src/fieldfriend/launch/fieldfriend.launch.py
```

**3. Drive.** Open `http://10.42.0.1:8080`: the control page (it talks to rosbridge on port `9090`). **Motor plot**, **Sensors** and **Tuning** open in their own tabs. Three modes, and the big **STOP** (or <kbd>Space</kbd>) always stops everything:

- **Manual:** drive with W A S D or the arrow keys.
- **Autonomous:** the indoor mode (follow two rows / one wall, A* round obstacles), START there.
- **Vineyard navigation:** record a route and drive it. Drive with the keys and press **Add waypoint** at the start and at the end of every alley (rover in the middle of the alley, level with the end posts; it stands still 3 s while the GPS is averaged; RTK needed). **Save** the route (load / delete it later), drive back to waypoint 1, then **Run navigation**: GPS to reach and line up with each alley, LiDAR row following inside, A* turns at the ends, and when it is blocked the page asks *go around / skip / wait*. STOP, **Manual** or closing the page pauses it; **Continue route** goes on. With no vine rows (e.g. a parking lot) it drives each recorded lane by GPS instead. Details: [Simulation/README.md](Simulation/README.md) step 11.

Both autonomous modes start with the robot, idle until started (they need the Livox driver and vineyard_nav in the container, see [Simulation/README.md](Simulation/README.md) steps 10–11). `autonomy:=false` leaves both out, `vineyard:=false` only the vineyard mode.

**4. GPS waypoints** (in a second container terminal):

```bash
# record: drive to each point, stand still for a few seconds, then save it
ros2 run gps_waypoints waypoint_recorder --ros-args -p file:=square
ros2 service call /waypoints/save std_srvs/srv/Trigger

# drive through them automatically (it first drives 3 m straight to find its heading)
ros2 run gps_waypoints waypoint_follower --ros-args -p file:=square
```

**After changing code** on the Mac, copy the file to the Jetson (`scp … fieldfriend@<ip>:~/aditya_ws/src/…`), then rebuild in the container:

```bash
cd /root/aditya_ws && colcon build --packages-select <package> && source install/setup.bash
```

**Safety:** keep a hand on an e-stop. The red buttons stop the motors in software only, so the main switch is still the hard stop.

## Graphs from the tests

Spinning on the spot on a smooth floor. It turns, but the speed swings about once per second as the tracks grip and slip. Current also stays on after stopping.

![Spinning on a smooth floor](docs/images/spin_smooth_floor.png)

On rough ground, straight driving needs only 3–8 A, but spinning stalls at the 20 A limit. At 59.7 s a sudden jolt makes the right motor's current overshoot to −27.7 A, and the ODrive switches it off.

![Rough ground test](docs/images/rough_ground_trip.png)

At standstill the sensor noise is small, so the motor current needs no extra filtering.

![Sensor noise at standstill](docs/images/sensor_noise_standstill.png)

## Known issues

- Spinning on the spot on rough ground needs more than 20 A.
- After the motors are stuck, the speed controller keeps pushing current at standstill (integrator windup).
- A sudden jolt can push the current over the ODrive's protection threshold, which switches a motor off. The other motor keeps driving.
- No brake resistor is fitted yet.
- The e-stop doesn't cut the motor power in hardware yet.

`documentation.docx` has the full details, evidence and next steps.
