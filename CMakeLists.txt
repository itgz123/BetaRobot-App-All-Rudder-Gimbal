# all_rudder_gimbal：云台 + 发射机构的模块清单
# 顶层 CMakeLists.txt 通过 import_module() 读取本文件。
#
# 基础框架阶段：app_cmd / app_gimbal / app_shoot 只有入口空实现，
# 后续按 app/all_rudder_gimbal/ob_gimbal/整体通信和接口/*.md 填充。
set(MODULE_SOURCES
    app/app.c
    app_cmd/app_cmd.c
    app_gimbal/app_gimbal.c
    app_shoot/app_shoot.c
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
