#!/bin/sh
set -eu

for unit in bxi-navigation-web.service bxi_rc_ros2.service; do
    systemctl set-property "$unit" AllowedCPUs=8-15
    systemctl show "$unit" -p Id -p AllowedCPUs -p EffectiveCPUs
done
