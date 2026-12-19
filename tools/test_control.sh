#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
lib=../../lib
flags=(-std=c23 -O2 -Wall -Wextra -Werror -Wshadow -Wconversion -DLIB_MATH_TRIG_LUT_STANDALONE -I. -Iapp -Iapp_cmd -Iapp_gimbal -Iapp_shoot -I"$lib/lib_math")
sources=(tools/test_control.c app_cmd/cmd_{input,control,reference,vofa}.c app_gimbal/gimbal_posture.c app_shoot/shoot_gate.c)
for name in lib_{signal,interlock,arbiter,input,constraint,planner,fsm_table,sequence,rearm,fault}; do
    flags+=(-I"$lib/$name" -D"${name^^}_STANDALONE" -D"${name^^}_USED")
    sources+=("$lib/$name/$name.c")
done
binary=$(mktemp)
trap 'rm -f "$binary"' EXIT
"${CC:-gcc}" "${flags[@]}" "${sources[@]}" -lm -o "$binary"
"$binary"
