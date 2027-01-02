#!/usr/bin/env bash
# Steady circle for the ggv measurement: fixed steering, speed up in steps.
#
#   ./circle_steps.sh right|left [1.5|2.0] [top speed, default 2.5]
#
# Needs straight_test.launch.xml running with speed:=0.0. Only sets parameters of
# /straight_drive: the car moves only in RB mode, and B stops it at any time.
set -u
side=${1:-}; radius=${2:-1.5}; top=${3:-2.5}
# [rad] commands that gave these radii on 2027-01-02. Left and right differ
# because the servo centre is off; measure again once vesc.yaml is corrected.
case "$side $radius" in
  "right 1.5") steer=-0.196 ;;  "left 1.5") steer=0.149 ;;
  "right 2.0") steer=-0.154 ;;  "left 2.0") steer=0.106 ;;
  *) echo "usage: $0 right|left [1.5|2.0] [top speed]"; exit 1 ;;
esac
awk "BEGIN{exit !($top >= 1.0 && $top <= 3.5)}" || { echo "top speed: 1.0 - 3.5"; exit 1; }

put() { timeout 5 ros2 param set /straight_drive "$1" "$2" >/dev/null; }
halt() { trap - INT TERM EXIT; put speed 0.0 || put speed 0.0; echo "speed 0"; }
trap 'halt; exit 130' INT TERM
trap halt EXIT

put speed 0.0 && put steering_angle "$steer" || { echo "/straight_drive not found"; exit 1; }
echo "$side, radius $radius m, steering $steer rad, up to $top m/s"
for n in 5 4 3 2 1; do echo "starts in $n (RB must be on, thumb on B)"; sleep 1; done
for step in 1.0:8 1.5:4 1.75:3 2.0:3 2.25:3 2.5:3 2.75:3 3.0:3 3.25:3 3.5:3; do
  speed=${step%:*}
  awk "BEGIN{exit !($speed <= $top)}" || break
  echo "  $speed m/s"
  put speed "$speed" || exit 1
  sleep "${step#*:}"
done
