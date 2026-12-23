#!/bin/bash
# A shell for running sim2real2sim's ROS packages (../src) against the real car.
#
#   ./scripts/sim2real2sim.sh      # first call: starts the container and builds
#   ./scripts/sim2real2sim.sh      # later calls: another shell in the same container
#
# It uses the car's own image (kros-car-new, ROS 2 Jazzy) with host networking
# and the car's ROS_DOMAIN_ID, so it sees the car's topics. ../src is mounted at
# /s2r/src, so a map saved under /s2r/src/car_loc_lidar/maps stays in the repo.
# The build output lives in the container and is gone when the first shell exits.
#
# PACKAGES selects what to build. The default is everything the car can use:
# teleop, the LiDAR / IMU / wheel / fusion localization, and the friction test
# (calibrate_env_pkg + bringup_pkg). car_loc_multicam is in it because the
# fusion node lives there, and car_loc_camera because bringup_pkg depends on it;
# their camera nodes stay off on the car (no environment cameras). car_viz is
# left out: foxglove_bridge.sh does its job. The MPC packages (mlp_control_pkg,
# sensor_mpc_pkg, nav_mpc_pkg) need the acados / l4casadi / torch that
# real/Dockerfile installs, so rebuild the image (build_image.sh) first.
#
# The MPC launch files default to the simulation container's paths, so the same
# folders are also mounted there: ../model at /workspaces/model (MPC_CONFIG_PATH
# default /workspaces/model/mpc_config.json) and ../car_run_data at
# /workspaces/car_run_data (default output_csv / events_csv).
set -e

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
S2R_ROOT="$(cd "$REPO_ROOT/.." && pwd)"
NAME=s2r_real
PACKAGES="${PACKAGES:-car_teleop car_loc_lidar car_loc_imu car_loc_wheel car_loc_fusion car_loc_multicam car_loc_camera calibrate_env_pkg bringup_pkg mlp_control_pkg sensor_mpc_pkg nav_mpc_pkg env_cam_car}"

if docker ps --format '{{.Names}}' | grep -qx "$NAME"; then
    exec docker exec -it "$NAME" bash --rcfile /s2r/.bashrc
fi

mkdir -p "$S2R_ROOT/car_run_data"

# The rc file builds once (in the first shell) and sources the result.
read -r -d '' RC <<EOF || true
source /opt/ros/\$ROS_DISTRO/setup.bash
cd /s2r
if [ ! -f /s2r/install/setup.bash ]; then
    colcon build --symlink-install --packages-select $PACKAGES
fi
source /s2r/install/setup.bash
alias r='cd /s2r && colcon build --symlink-install --packages-select $PACKAGES && source install/setup.bash'
PS1='(s2r_real) \w\$ '
EOF

exec docker run -it --rm \
    --name "$NAME" \
    --network host \
    --ipc host \
    --env-file "$REPO_ROOT/docker/compose/.env" \
    -v "$S2R_ROOT/src:/s2r/src" \
    -v "$S2R_ROOT/scripts:/s2r/scripts" \
    -v "$S2R_ROOT/car_run_data:/s2r/car_run_data" \
    -v "$S2R_ROOT/model:/workspaces/model" \
    -v "$S2R_ROOT/car_run_data:/workspaces/car_run_data" \
    -e MPC_CONFIG_PATH=/workspaces/model/mpc_config.json \
    -w /s2r \
    --entrypoint bash \
    kros-car-new:latest \
    -c "printf '%s\n' \"\$1\" > /s2r/.bashrc && exec bash --rcfile /s2r/.bashrc" _ "$RC"
