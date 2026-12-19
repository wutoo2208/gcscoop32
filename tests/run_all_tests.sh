#!/usr/bin/env bash
set -euo pipefail

cd /mnt/e/gcs-gold-medal-main/yyb_stm32
mkdir -p /tmp/nav2027_tests

COMMON_FLAGS="-std=c99 -Wall -Wextra -Werror -O2 -INav2027"

for YAW in 0 90 -90 180; do
  gcc $COMMON_FLAGS -DSTART_YAW_DEG=$YAW tests/test_path_plan.c -lm -o /tmp/nav2027_tests/test_path_plan_$YAW
  /tmp/nav2027_tests/test_path_plan_$YAW
done

gcc $COMMON_FLAGS tests/test_rplidar_s2_grid.c Nav2027/Lidar_S2.c Nav2027/Map_Plan.c -lm -o /tmp/nav2027_tests/test_rplidar_s2_grid
/tmp/nav2027_tests/test_rplidar_s2_grid

gcc $COMMON_FLAGS tests/test_odom_and_task2027.c Nav2027/Odom_Pos.c Nav2027/Task_Code.c -lm -o /tmp/nav2027_tests/test_odom_and_task2027
/tmp/nav2027_tests/test_odom_and_task2027

for YAW in 0 90 -90 180; do
  gcc $COMMON_FLAGS -DSTART_YAW_DEG=$YAW tests/test_closed_loop_sim.c Nav2027/Map_Plan.c Nav2027/Chassis_Ctrl.c Nav2027/Route_Run.c Nav2027/Odom_Pos.c -lm -o /tmp/nav2027_tests/test_closed_loop_sim_$YAW
  /tmp/nav2027_tests/test_closed_loop_sim_$YAW
done

for YAW in 0 90 -90 180; do
  gcc $COMMON_FLAGS -DSTART_YAW_DEG=$YAW tests/test_mission_runner_e2e.c Nav2027/Mission_2027.c Nav2027/Map_Plan.c Nav2027/Lidar_S2.c Nav2027/Odom_Pos.c Nav2027/Chassis_Ctrl.c Nav2027/Route_Run.c Nav2027/Task_Code.c -lm -o /tmp/nav2027_tests/test_mission_runner_e2e_$YAW
  /tmp/nav2027_tests/test_mission_runner_e2e_$YAW
done

rm -rf /tmp/nav2027_tests
echo "ALL_NAV2027_C99_TESTS_PASSED"
