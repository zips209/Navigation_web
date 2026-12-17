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
# Keep the two SMT siblings on the same energy preference. This leaves
# frequency selection and thermal limits under intel_pstate control.
epp=/sys/devices/system/cpu/cpu[01]/cpufreq/energy_performance_preference
cat > "/etc/systemd/system/$unit.d/pointlio-cpus.conf" <<EOF
[Service]
CPUAffinity=8-15
ExecStartPre=-/bin/sh -c 'echo performance | /usr/bin/tee $epp >/dev/null'
ExecStopPost=-/bin/sh -c 'echo balance_performance | /usr/bin/tee $epp >/dev/null'
EOF
systemctl daemon-reload
systemctl set-property bxi-navigation-web.service AllowedCPUs=8-15
systemctl set-property "$unit" AllowedCPUs=0-1,8-15

# Apply to the running navigation stack without restarting localization.
group=$(systemctl show "$unit" -p ControlGroup --value)
if [ -n "$group" ]; then
    echo performance | tee $epp >/dev/null
    while read -r pid; do
        case "$(readlink "/proc/$pid/exe")" in
            */point_lio/pointlio_mapping) cpus=0-1 ;;
            *) cpus=8-15 ;;
        esac
        taskset -apc "$cpus" "$pid" >/dev/null
    done < "/sys/fs/cgroup$group/cgroup.procs"
fi
systemctl show bxi-navigation-web.service "$unit" -p Id -p EffectiveCPUs -p CPUAffinity
