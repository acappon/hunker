#!/bin/bash
# Start the whole robot: game controller (joy_node), BNO085 IMU driver and RobotNode.
# Used by hunker.service at power-up (and by hand, with the service stopped).
#
# The three programs are started directly, not through `ros2 launch`: at a cold boot the
# Python launcher took 7.2 s before any node started (2026-12-13). This script does the same
# job as sw/hunker/launch/hunker_all.launch.py (kept for reference and manual use):
#  - same node names and parameters;
#  - if any one program exits, the others are stopped and the script exits non-zero, so
#    hunker.service (Restart=on-failure) restarts the whole set;
#  - on SIGINT/SIGTERM it stops all three and waits for a clean exit (RobotNode sends the
#    disable heartbeat and turns the lights off on the way out), then exits 0.
# Output lines are prefixed [joy] / [imu] / [robot] in the journal.
#
# --disable-external-lib-logs: no ~/.ros/log/<node>_*.log files. ROS wrote every log line to
# that file on the SD card from inside the caller, i.e. from RobotNode's control loop. When
# the card is busy a small write can block for over a second (measured 1.7 s, 2026-12-13),
# and it froze the loop for 926 ms right after boot (-> /joy stale -> e-stop). Log lines
# still reach the journal through stdout (a pipe, buffered in memory).
#
# The whole script is inside main(), called on the last line: bash reads a script from disk
# as it runs, so editing this file under a running copy used to make that copy execute
# pieces of the new text (it started a second RobotNode, 2026-12-13). A function is read
# completely before it runs.

main() {
    uptime_s() { cut -d' ' -f1 /proc/uptime; }
    echo "run_hunker: start at uptime $(uptime_s) s"

    # Sourcing the three setup scripts took 4.6 s at a cold boot (2026-12-13). They always
    # produce the same variables, so the result is cached: only the variables they add or
    # change, as "declare -gx" lines (-g: global, since this runs inside main()). The cache
    # is rebuilt whenever a setup script is newer than it; colcon rewrites install/setup.bash
    # on every build, and an apt update of ROS rewrites /opt/ros/jazzy/setup.bash.
    local ros_setups=(/opt/ros/jazzy/setup.bash
                      /home/viking/hunker/sw/ros_ws/install/setup.bash
                      /home/viking/hunker/sw/hunker/install/setup.bash)
    local env_cache=/home/viking/hunker/.ros_env_cache
    local cache_ok=1 f
    [ -s "$env_cache" ] || cache_ok=0
    for f in "${ros_setups[@]}"; do [ "$f" -nt "$env_cache" ] && cache_ok=0; done
    if [ $cache_ok -eq 1 ]; then
        source "$env_cache"
        echo "run_hunker: ROS environment ready (cached) at uptime $(uptime_s) s"
    else
        local before
        before=$(export -p)
        for f in "${ros_setups[@]}"; do source "$f"; done
        comm -13 <(sort <<<"$before") <(export -p | sort) \
            | sed 's/^declare -x /declare -gx /' > "$env_cache.tmp" \
            && mv "$env_cache.tmp" "$env_cache"
        echo "run_hunker: ROS environment ready (sourced, cache rebuilt) at uptime $(uptime_s) s"
    fi

    export RCUTILS_COLORIZED_OUTPUT=0
    export RCUTILS_LOGGING_BUFFERED_STREAM=0   # one journal line per message, no batching

    IMU_PARAMS=/home/viking/hunker/sw/ros_ws/install/bno08x_ros2_driver/share/bno08x_ros2_driver/config/bno085_i2c.yaml

    pids=()
    start() {   # start <tag> <command...>: run it in the background, output prefixed by [tag]
        local tag=$1; shift
        # The prefixing sed ignores SIGINT/SIGTERM (systemd signals the whole cgroup), so the
        # shutdown messages still get through; it exits when the program closes its output.
        "$@" > >(trap '' INT TERM; exec sed -u "s/^/[$tag] /") 2>&1 &
        pids+=($!)
    }

    # RobotNode treats the controller as disconnected (and e-stops if enabled) when no /joy
    # message arrives for 0.5 s; autorepeat keeps messages flowing while the sticks are still.
    NO_LOG_FILE=--disable-external-lib-logs
    start joy   /opt/ros/jazzy/lib/joy/joy_node --ros-args $NO_LOG_FILE -r __node:=joy_node \
                    -p autorepeat_rate:=20.0 -p deadzone:=0.05
    start imu   /home/viking/hunker/sw/ros_ws/install/bno08x_ros2_driver/lib/bno08x_ros2_driver/bno08x_driver \
                    --ros-args $NO_LOG_FILE -r __node:=bno08x_driver --params-file "$IMU_PARAMS"
    start robot /home/viking/hunker/sw/hunker/install/robot/lib/robot/RobotNode --ros-args $NO_LOG_FILE -r __node:=RobotNode

    signalled=0
    trap 'signalled=1' INT TERM

    # Wait until any program exits or a signal arrives, then stop the rest.
    wait -n "${pids[@]}"
    status=$?
    if [ $signalled -eq 0 ]; then
        echo "run_hunker: a program exited (status $status), stopping the others"
    fi
    kill -INT "${pids[@]}" 2>/dev/null

    # Give them time to shut down cleanly (hunker.service allows 10 s before SIGKILL).
    for _ in $(seq 80); do
        alive=0
        for p in "${pids[@]}"; do kill -0 "$p" 2>/dev/null && alive=1; done
        [ $alive -eq 0 ] && break
        sleep 0.1
    done
    wait

    [ $signalled -eq 1 ] && exit 0   # normal stop (systemctl stop, Ctrl-C)
    exit 1                           # a program died: let systemd restart everything
}

main "$@"; exit $?
