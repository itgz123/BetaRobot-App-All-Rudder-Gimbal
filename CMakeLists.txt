# 工程入口：最低要求 CMake 3.25，启用 C、C++ 和汇编（含 MCU 启动代码）。
cmake_minimum_required(VERSION 3.25)
cmake_path(GET CMAKE_CURRENT_SOURCE_DIR FILENAME APP_NAME)
project("${APP_NAME}" LANGUAGES C CXX ASM)

# 加载框架子模块提供的 betarobot_* 函数；应用根目录名同时作为工程名、固件目标名和输出文件名。
add_subdirectory(BetaRobot)
add_executable(${PROJECT_NAME})

# 应用源码：只列应用自己维护的文件，框架、CubeMX 和启动文件由 betarobot_firmware 添加。
target_sources(${PROJECT_NAME} PRIVATE
    app/app.c                                # 应用初始化、任务与消息队列
    app_cmd/app_cmd.c                        # 汇总遥控和视觉输入，向各执行模块发布指令
    app_cmd/cmd_input.c                      # 遥控输入处理与通道映射
    app_cmd/cmd_control.c                    # 控制模式选择与指令决策
    app_cmd/cmd_reference.c                  # 生成目标值并限制运动轨迹
    app_cmd/cmd_vofa.c                       # 组装发射机构的 VOFA 诊断数据
    app_gimbal/gimbal_posture.c              # 云台姿态状态机与下 Pitch 轴力矩计算
    app_gimbal/app_gimbal.c                  # 三轴电机控制与 IMU 姿态反馈
    app_shoot/app_shoot.c                    # 发射机构控制任务
    app_shoot/shoot_gate.c                   # 发射许可与指令有效性检查
    app_comm_proto_visual/app_proto_visual.c # 视觉通信协议编解码与 CRC 校验
)

# 头文件搜索路径：相对于应用根目录。PRIVATE 表示只对本固件目标生效。
target_include_directories(${PROJECT_NAME} PRIVATE
    .                     # 全局参数 app_parameter.h 和硬件定义 robot_def.h
    app                   # 任务公共接口、模块间消息和 app_vofa_cfg.h
    app_cmd               # 指令处理接口
    app_gimbal            # 云台控制与姿态接口
    app_shoot             # 发射控制与许可接口
    app_comm_proto_visual # 视觉通信协议接口
)

# 硬件配置：板型、CubeMX 工程和外设映射分别选择。CACHE 值会保留，可用 cmake -D变量名=值 覆盖。
# 板型：DM_MC02、DJI_A 或 DJI_C。决定 CPU/FPU 参数、启动文件、链接脚本和调试配置。
set(BETAROBOT_BOARD DM_MC02 CACHE STRING "Board profile")

# 内置 CubeMX 工程：对应 BetaRobot/cubemx/<名称>。仅修改板型不会同步修改此项。
set(BETAROBOT_HAL_CONFIG DM_MC02 CACHE STRING "Built-in CubeMX project")

# 自定义 CubeMX 工程根目录，须包含 cmake/stm32cubemx/CMakeLists.txt，且芯片须与板型匹配。
# 选择顺序：HAL_DIR 非空时优先使用该目录，否则使用 HAL_CONFIG；两者都为空时按板型选取。
set(BETAROBOT_HAL_DIR "" CACHE PATH "Application CubeMX directory")

# 自定义外设映射目录，须同时提供 bsp_map.c 和 bsp_map.h。留空使用 BetaRobot/bsp/bsp_map/<板型>。
# 改用自定义 CubeMX 不会自动切换映射；外设或引脚有变化时需同步调整映射。
set(BETAROBOT_BSP_MAP_DIR "" CACHE PATH "Application bsp_map.c/.h directory")

# 应用直接使用的框架模块。框架递归补齐依赖、去重，并为启用的模块定义 <模块名>_USED。
betarobot_use(
    # 板级支持
    BSP_APP                   # 周期任务调度、耗时监测与超时上报
    BSP_FREERTOS_STATUS       # 通过 FreeRTOS 钩子采集任务状态和栈余量，供调试器查看
    BSP_CAN_LIST_LUT          # 用查找表加速 CAN 接收时的列表 ID 匹配
    BSP_LOG                   # 板端日志记录与输出

    # 数学、状态机与控制逻辑
    LIB_MATH_TRIG_LUT         # 三角函数查表，表类型和精度在下方配置
    LIB_FSM_TABLE             # 按状态转移表执行有限状态机
    LIB_ARBITER               # 在多个候选指令源之间仲裁
    LIB_INTERLOCK             # 检查安全互锁条件并记录阻止动作的原因
    LIB_SIGNAL                # 信号边沿检测等基础处理
    LIB_INPUT                 # 输入通道处理与映射
    LIB_REARM                 # 检查释放、回中或确认等重新使能条件
    LIB_SEQUENCE              # 管理多步动作的执行、取消与超时
    LIB_CONSTRAINT            # 合并控制量的上下限约束
    LIB_FAULT                 # 故障检测与状态管理
    LIB_CRC_TABLES            # CRC 校验查找表
    LIB_LQR                   # 线性二次型调节器（LQR）
    LIB_MOTOR                 # 电机反馈处理与位置、速度、电流级联 PID
    LIB_AXIS_PID_LITE         # 轻量级单轴 PID 控制
    LIB_TRAJ                  # 运动轨迹生成与速度、加速度等约束

    # 设备驱动、姿态估计与通信
    DRV_BUZZER                # 蜂鸣器驱动
    DRV_SBUS                  # SBUS 遥控接收与解码
    DRV_DMMOTOR               # 达妙电机指令发送与反馈解析
    DRV_DJIMOTOR_BROADCAST    # DJI 电机分组广播控制与反馈解析
    DRVLIB_BMI088_KALMAN_ESKF # BMI088 惯性测量与误差状态卡尔曼滤波姿态估计
    DRV_COMM                  # 通信收发与协议对接
    VOFA                      # VOFA+ JustFloat 串口遥测
)

# 本固件的编译宏，应用和编入同一目标的框架源码共用。
target_compile_definitions(${PROJECT_NAME} PRIVATE
    # 只指定驱动读取的配置头文件；串口、录波模式和通道数在 app/app_vofa_cfg.h 中设置。
    VOFA_CONFIG_HEADER="app_vofa_cfg.h"

    # 三角函数查表的两个参数必须同时设置。当前为全周期、最高精度，表占约 32 KiB Flash。
    LIB_MATH_TRIG_LUT_SPEED=1 # 0：四分之一周期表，节省 Flash；1：全周期表，省去象限映射
    LIB_MATH_TRIG_LUT_PREC=3  # 0～3：精度从低到高，每升一档表的分段数翻倍
)

# 汇总板型、CubeMX 和模块依赖，配置编译与链接，默认生成 ELF、MAP、BIN 和 HEX。
# DISASSEMBLY：额外生成反汇编 .lst 文件；READELF：在构建目录的 readelf/ 下导出 ELF 分析报告。
betarobot_firmware(${PROJECT_NAME} DISASSEMBLY READELF)

# 必须在 betarobot_firmware 之后调用。ALL 启用框架已实现的全部 JSF AV 规则，也可换成以下任意组合：
# WARNINGS：对自有源码启用额外告警；WERROR：将自有源码的编译告警视为错误。
# STACK_PROTECTOR：启用栈保护；STACK_USAGE：生成各函数的栈用量报告（.su）。
# NO_HEAP：链接后扫描堆分配相关符号，发现时仅告警，不中断构建。
# NO_EXCEPTIONS：禁用 C++ 异常；NO_RTTI：禁用 C++ 运行时类型信息。
betarobot_jsf_av(${PROJECT_NAME} ALL)
