#!/bin/sh
set -eu

# The gateway's cgroup must include the performance core, but only Point-LIO
# should use it. Other nodes inherit the gateway's narrower affinity.
unit=bxi_rc_ros2.service
launch=/opt/bxi/bxi_rc_slam/install/share/point_lio/launch/point_lio_with_mapping_control.launch.py
if ! grep -Fq 'executable="pointlio_mapping", prefix="taskset -c 0-1",' "$launch"; then
    sed -i '/executable="pointlio_mapping",$/s/$/ prefix="taskset -c 0-1",/' "$launch"
fi
install -d "/etc/systemd/system/$unit.d"
printf '[Service]\nCPUAffinity=8-15\n' > "/etc/systemd/system/$unit.d/pointlio-cpus.conf"
systemctl daemon-reload
systemctl set-property bxi-navigation-web.service AllowedCPUs=8-15
systemctl set-property "$unit" AllowedCPUs=0-1,8-15

# Apply to the running navigation stack without restarting localization.
group=$(systemctl show "$unit" -p ControlGroup --value)
if [ -n "$group" ]; then
    while read -r pid; do
        case "$(readlink "/proc/$pid/exe")" in
            */point_lio/pointlio_mapping) cpus=0-1 ;;
            *) cpus=8-15 ;;
        esac
        taskset -apc "$cpus" "$pid" >/dev/null
    done < "/sys/fs/cgroup$group/cgroup.procs"
fi
systemctl show bxi-navigation-web.service "$unit" -p Id -p EffectiveCPUs -p CPUAffinity
