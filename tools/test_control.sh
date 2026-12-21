#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
lib=../../lib
flags=(-std=c23 -O2 -Wall -Wextra -Werror -Wshadow -Wconversion -DLIB_MATH_TRIG_LUT_STANDALONE -I. -Iapp -Iapp_cmd -Iapp_gimbal -Iapp_shoot -I"$lib/lib_math")
sources=(tools/test_control.c app_cmd/cmd_{input,control,reference,vofa}.c app_gimbal/gimbal_posture.c app_shoot/shoot_gate.c)
# app_parameter.h 需要轴控阶段枚举；此处只回放 app 逻辑，轴控算法由 lib/tools/test_control.sh 单独验证。
flags+=(-I"$lib/lib_axis_lite" -I"$lib/lib_control" -I"$lib/lib_fsm_table" -I"$lib/lib_traj" -I"$lib/lib_traj/lib_traj_jerk")
sources+=("$lib/lib_fsm_table/lib_fsm_table.c" "$lib/lib_traj/lib_traj.c" "$lib/lib_traj/lib_traj_jerk/lib_traj_jerk.c")
flags+=(-DLIB_FSM_TABLE_STANDALONE -DLIB_FSM_TABLE_USED -DLIB_TRAJ_STANDALONE -DLIB_TRAJ_USED)
for name in lib_{signal,interlock,arbiter,input,constraint,sequence,rearm,fault}; do
    flags+=(-D"${name^^}_STANDALONE" -D"${name^^}_USED")
    sources+=("$lib/lib_control/$name.c")
done
binary=$(mktemp)
trap 'rm -f "$binary"' EXIT
"${CC:-gcc}" "${flags[@]}" "${sources[@]}" -lm -o "$binary"
"$binary"
