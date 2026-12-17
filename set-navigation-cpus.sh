#!/bin/sh
set -eu

# CPUs 0 and 1 share one physical core. Keep Point-LIO on CPU 1, away
# from CPU 0's interrupt load. Other nodes inherit the gateway's affinity.
unit=bxi_rc_ros2.service
launch=/opt/bxi/bxi_rc_slam/install/share/point_lio/launch/point_lio_with_mapping_control.launch.py
if ! grep -Fq 'executable="pointlio_mapping", prefix="taskset -c 1",' "$launch"; then
    sed -Ei 's/(executable="pointlio_mapping",)( prefix="taskset -c 0-1",)?$/\1 prefix="taskset -c 1",/' "$launch"
fi
install -d "/etc/systemd/system/$unit.d"
epp=/sys/devices/system/cpu/cpu1/cpufreq/energy_performance_preference
cat > "/etc/systemd/system/$unit.d/pointlio-cpus.conf" <<EOF
[Service]
CPUAffinity=8-15
ExecStartPre=-/bin/sh -c 'echo performance > $epp'
ExecStopPost=-/bin/sh -c 'echo balance_performance > $epp'
EOF
systemctl daemon-reload
systemctl set-property bxi-navigation-web.service AllowedCPUs=8-15
systemctl set-property "$unit" AllowedCPUs=1,8-15

# Apply to the running navigation stack without restarting localization.
group=$(systemctl show "$unit" -p ControlGroup --value)
if [ -n "$group" ]; then
    echo performance > "$epp"
    while read -r pid; do
        case "$(readlink "/proc/$pid/exe")" in
            */point_lio/pointlio_mapping) cpus=1 ;;
            *) cpus=8-15 ;;
        esac
        taskset -apc "$cpus" "$pid" >/dev/null
    done < "/sys/fs/cgroup$group/cgroup.procs"
fi
systemctl show bxi-navigation-web.service "$unit" -p Id -p EffectiveCPUs -p CPUAffinity
