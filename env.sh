# Source this file from Bash. Keep runtime files and logs in this project.
export FOC_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
export PYTHONDONTWRITEBYTECODE=1
export HOME="$FOC_ROOT/.runtime/home" TMPDIR="$FOC_ROOT/.runtime/tmp"
export ROS_HOME="$HOME/.ros" ROS_LOG_DIR="$HOME/.ros/log"
export XDG_CACHE_HOME="$HOME/.cache" XDG_CONFIG_HOME="$HOME/.config"
export GZ_HOMEDIR="$HOME" GZ_LOG_PATH="$HOME/.gz/log"
export ROS_DOMAIN_ID="${FOC_ROS_DOMAIN:-72}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST FASTDDS_BUILTIN_TRANSPORTS=UDPv4
mkdir -p "$TMPDIR" "$HOME" "$ROS_LOG_DIR" "$GZ_LOG_PATH"
source /opt/ros/jazzy/setup.bash
export ROS2CLI_DISABLE_DAEMON=1
export FOC_BIN="$FOC_ROOT/build/bin"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$FOC_ROOT/build${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
export GZ_PARTITION=foc3d_solver
ulimit -c 0
