# All Rudder Gimbal

以此目录为应用根目录，不要在 `BetaRobot/` 内构建。需要 CMake ≥ 3.25、Ninja 和支持 C23 的 Arm GNU Toolchain（验证版本 15.2）。

```bash
git submodule update --init BetaRobot
cmake --preset default
cmake --build --preset Debug
cmake --build --preset Release
bash tools/test_control.sh
```

固件位于 `build/{Debug,Release}/<应用根目录名>.elf`，同目录生成同名的 BIN、HEX、MAP 和 LST。用 VS Code 打开应用根目录，调试配置通过 `${workspaceFolderBasename}` 定位固件。调试文件位于 `build/debug/`。连接 DAP-Link 后可运行 `cmake --build --preset Debug --target download_dap`。

默认板型和 CubeMX 均为 `DM_MC02`。模块依赖、查表选项和 JSF AV 策略见 `CMakeLists.txt`。使用自定义 CubeMX 和 `bsp_map`、初始化新应用及更新框架的步骤见 `BetaRobot/readme.md`。

VOFA 串口和录波模式在 `app/app_vofa_cfg.h` 中配置。将 `VOFA_MODE` 设为 `VOFA_MODE_PITCH`（默认，23 通道）、`VOFA_MODE_YAW`（23 通道）、`VOFA_MODE_IMU`（19 通道）或 `VOFA_MODE_SHOOT`（40 通道），重新编译即可。通道数不含 CH0 时间戳。
