# all_rudder_gimbal：云台 + 发射机构的模块清单
# 顶层 CMakeLists.txt 通过 import_module() 读取本文件。
#
set(MODULE_SOURCES
    app/app.c
    app_cmd/app_cmd.c
    app_cmd/cmd_input.c
    app_cmd/cmd_control.c
    app_cmd/cmd_reference.c
    app_cmd/cmd_vofa.c
    app_gimbal/gimbal_posture.c
    app_gimbal/app_gimbal.c
    app_shoot/app_shoot.c
    app_shoot/shoot_gate.c
    app_comm_proto_visual/app_proto_visual.c
)

set(MODULE_INCLUDE_DIRS
    .
    app
    app_cmd
    app_gimbal
    app_shoot
    app_comm_proto_visual
)
