#!/usr/bin/env bash
set -euo pipefail

cd /mnt/e/gcs-gold-medal-main/yyb_stm32
mkdir -p /tmp/nav2027_tests

COMMON_FLAGS="-std=c99 -Wall -Wextra -Werror -O2 -INav2027"

for YAW in 0 90 -90 180; do
  gcc $COMMON_FLAGS -DNAV_START_YAW_DEG=$YAW tests/test_path_plan.c -lm -o /tmp/nav2027_tests/test_path_plan_$YAW
  /tmp/nav2027_tests/test_path_plan_$YAW
done

gcc $COMMON_FLAGS tests/test_rplidar_s2_grid.c Nav2027/rplidar_s2_grid.c Nav2027/nav_path_plan.c -lm -o /tmp/nav2027_tests/test_rplidar_s2_grid
/tmp/nav2027_tests/test_rplidar_s2_grid

gcc $COMMON_FLAGS tests/test_odom_and_task2027.c Nav2027/odom_protocol.c Nav2027/task_2027.c -lm -o /tmp/nav2027_tests/test_odom_and_task2027
/tmp/nav2027_tests/test_odom_and_task2027

for YAW in 0 90 -90 180; do
  gcc $COMMON_FLAGS -DNAV_START_YAW_DEG=$YAW tests/test_closed_loop_sim.c Nav2027/nav_path_plan.c Nav2027/nav_chassis_ctrl.c Nav2027/nav_path_follower.c Nav2027/odom_protocol.c -lm -o /tmp/nav2027_tests/test_closed_loop_sim_$YAW
  /tmp/nav2027_tests/test_closed_loop_sim_$YAW
done

for YAW in 0 90 -90 180; do
  gcc $COMMON_FLAGS -DNAV_START_YAW_DEG=$YAW tests/test_mission_runner_e2e.c Nav2027/nav_mission_runner.c Nav2027/nav_path_plan.c Nav2027/rplidar_s2_grid.c Nav2027/odom_protocol.c Nav2027/nav_chassis_ctrl.c Nav2027/nav_path_follower.c Nav2027/task_2027.c -lm -o /tmp/nav2027_tests/test_mission_runner_e2e_$YAW
  /tmp/nav2027_tests/test_mission_runner_e2e_$YAW
done

rm -rf /tmp/nav2027_tests
echo "ALL_NAV2027_C99_TESTS_PASSED"
