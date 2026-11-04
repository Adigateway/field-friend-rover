#!/bin/bash
# Read-only system survey of the Field Friend Jetson. Changes nothing,
# and does not start any stopped containers (one might auto-launch the motor driver).
OUT=~/fieldfriend_report.txt
exec > >(tee "$OUT") 2>&1
s(){ echo; echo "################ $1"; }

s "SYSTEM"
whoami; hostname; uname -a; head -4 /etc/os-release
cat /etc/nv_tegra_release 2>/dev/null
date; df -h /; free -h; uptime

s "USB DEVICES"
lsusb
lsusb -t
s "SERIAL / VIDEO / INPUT DEVICES"
ls -l /dev/ttyACM* /dev/ttyUSB* /dev/ttyTHS* /dev/video* 2>/dev/null
ls -l /dev/serial/by-id/ 2>/dev/null
ls -l /dev/input/by-id/ 2>/dev/null
grep -E "Name|Handlers" /proc/bus/input/devices 2>/dev/null
ls /etc/udev/rules.d/

s "NETWORK (no passwords)"
ip -brief addr
nmcli device status 2>/dev/null
nmcli -f NAME,TYPE,DEVICE,AUTOCONNECT connection show 2>/dev/null
for i in $(ls /sys/class/net | grep wlan); do echo "-- $i"; iw dev $i info 2>/dev/null | grep -E "type|ssid"; done

s "ROS ON HOST"
ls /opt/ros 2>/dev/null
grep -n ros ~/.bashrc 2>/dev/null

s "DOCKER"
docker --version
docker ps -a --format 'table {{.Names}}\t{{.Image}}\t{{.Status}}\t{{.Command}}'
docker images
for c in $(docker ps -aq); do
  echo "---- container $c"
  docker inspect "$c" --format 'Name={{.Name}} Image={{.Config.Image}}
Privileged={{.HostConfig.Privileged}} Net={{.HostConfig.NetworkMode}} Restart={{.HostConfig.RestartPolicy.Name}}
Runtime={{.HostConfig.Runtime}}
Mounts={{range .Mounts}}{{.Source}} -> {{.Destination}} | {{end}}
Devices={{range .HostConfig.Devices}}{{.PathOnHost}} | {{end}}
Cmd={{.Config.Cmd}} Entrypoint={{.Config.Entrypoint}}
Env={{range .Config.Env}}{{.}} | {{end}}'
done

s "FILES: workspaces / Dockerfiles / scripts"
find / -xdev \( -name "*_ws" -type d -o -name Dockerfile -o -name "docker-compose*.yml" \
  -o -name "start_robot_control.sh" -o -name "*.launch.py" -path "*fieldfriend*" \) \
  -not -path "/proc/*" -not -path "/usr/share/*" 2>/dev/null
ls -la ~
ls -la ~/Desktop 2>/dev/null

s "AUTOSTART (systemd / cron / rc.local)"
systemctl list-unit-files --state=enabled --no-pager | grep -viE "^(systemd|dbus|getty)"
crontab -l 2>/dev/null; cat /etc/rc.local 2>/dev/null
ls ~/.config/autostart 2>/dev/null

s "HOST SHELL HISTORY (last 300)"
tail -n 300 ~/.bash_history 2>/dev/null

s "INSIDE RUNNING CONTAINERS (stopped ones are skipped)"
for c in $(docker ps -q); do
  echo "==== $c"
  docker exec "$c" bash -c '
    head -2 /etc/os-release; ls /opt/ros
    for ws in $(find / -xdev -maxdepth 3 -type d -name "*_ws" 2>/dev/null); do
      echo "== WS $ws"; ls $ws $ws/src
      find $ws/src -type f \( -name "*.py" -o -name "*.xml" -o -name "*.sh" -o -name "*.yaml" -o -name "setup.cfg" \) | grep -v /test/
    done
    pip3 show odrive 2>/dev/null | head -2
    env | grep -E "ROS|RMW"
    tail -n 300 /root/.bash_history 2>/dev/null
  '
done
echo; echo "DONE -> $OUT"
