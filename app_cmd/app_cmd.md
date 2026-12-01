## 按键

### 1. sbus按键

1. 摇杆：ch0~3
2. 开关：ch4~7
3. 旋钮：ch8~9

| ch  | 功能     |
| --- | -------- |
| 0   | chassis  |
| 1   | chassis  |
| 2   | gimbal   |
| 3   | gimbal   |
| 4   | 总使能   |
| 5   | 视觉使能 |
| 6   | 底盘模式 |
| 7   | 开火     |
| 8   | 底盘模式 |
| 9   | 开火模式 |

### 2. refer按键/键鼠

### 1. cmd2gimbal

1. ch4总使能
2. 控制
   1. ch2,ch3摇杆积分
   2. refer摇杆积分
   3. 视觉情况下直接角度速度加速度

### 2. cmd2chassis

1. ch4总使能
2. ch0,ch1速度旋转到底盘坐标系（vxvy）
3. ch6,ch8综合算出模式（mode）
   1. ch8:失能，自由，普通，普通+额外功率
   2. ch6:过洞，跟随，小陀螺

4. 给w速度前馈（当前gimbal的yaw速度）

|        | 失能    | 自由 | 普通   | 普通+额外功率  |
| ------ | ------- | ---- | ------ | -------------- |
| 过洞   | disable | free | hole   | hole + power   |
| 跟随   | disable | free | follow | follow + power |
| 小陀螺 | disable | free | gyro   | gyro + power   |

1. disable：mode失能，其他给0
2. free：mode自由，vxvy从云台指向旋转到底盘坐标系方向，w给0
3. hole：mode过洞，vxvy从云台指向旋转到底盘坐标系方向，w给gimbal的yaw速度（底盘需要保证对齐）
4. follow：mode跟随，vxvy从云台指向旋转到底盘坐标系方向，w给gimbal的yaw速度（底盘需要保证对齐）
5. gyro：mode小陀螺，vxvy从云台指向旋转到底盘坐标系方向，w给0
6. " + power"：底盘功率限制提高

### 3. cmd2shoot

### 4. cmd2visual
