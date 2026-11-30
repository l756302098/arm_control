# Install

## 现场轨迹回放（aubo_replay）

`aubo_replay` 是独立的 C++ `main` 程序，仅链接本仓库自带的 Aubo SDK，不依赖 locomotion 或 OpenMindOS。`include/aubo_plugin.h` 和 `src/aubo_plugin.cpp` 移植了回放所需的 `LocWaypoint::MakeJoint/MakeCartesian` 与 `AuboPlugin::MoveX` 接口；回放程序只通过 `MoveX` 下发轨迹。CSV 中 `type=1` 使用位姿执行 `moveLine`，`type=2` 使用六轴关节角执行 `moveJoint`。位姿单位为米/弧度，关节角单位为弧度。

这是面向 CSV 回放的独立接口子集，并非 locomotion 原插件的完整移植：它没有 `ServerBase` 参数系统和现场的等级参数映射。CSV 中 `execution_index/execution_total` 定义一次下发的完整轨迹组，例如 `1/2, 2/2` 和 `1/4, 2/4, 3/4, 4/4` 是两组；程序分别调用一次 `MoveX`，不会混合相邻组。默认对多点组使用混合轨迹，单点组逐点执行；`--mode sequential` 则对所有组逐点执行。混合组最多 9 点，超出会报错。RTDE 订阅 `R1_message`、`line_number` 和机器人/安全/运行状态；控制器消息与安全状态变化会打印到标准错误输出，故障或安全状态异常会中止回放。非零等级参数会返回错误。

```bash
cmake -S . -B build
cmake --build build -j2
./build/aubo_replay                         # 读取默认现场 CSV，立即打印所有路点
./build/aubo_replay --realtime              # 按 elapsed_ms 时间戳模拟回放
./build/aubo_replay --csv /path/to/waypoints.csv
./build/aubo_replay --mode sequential         # 选择逐点模式；默认 blend
```

默认 CSV 路径为 `/home/li/ai_ws/yourdfpy/waypoints.csv`。离线模式不连接机械臂。只有显式使用 `--execute --ip <机器人地址>` 才会下发运动指令；机械臂需由现场操作员提前置于 Running 状态。例如：

```bash
./build/aubo_replay --execute --ip 192.168.1.10 --mode blend --blend-radius 0.01 --acc 0.2 --vel 0.2
```

如果控制器需要登录凭据，可添加 `--user NAME --password PASSWORD`。真机模式按 CSV 组顺序执行，混合模式等待每组完成，逐点模式等待每点完成；它不强制复现日志中各组的间隔时间。执行前应在现场确认工作空间、工装、障碍物和速度参数。`--realtime` 仅影响离线模拟。

回放日志由 `src/log.c`/`src/log.h` 写入当前工作目录的 `logs/aubo_replay/`，包括组进度、路点、运动命令、RTDE 状态与告警、执行错误。可设置 `AUBO_REPLAY_LOG_DIR=/path/to/logs` 改变目录；日志目录无法创建时程序会报错并退出。

### 1. **安装前缀设置**

- 如果未指定安装目录，默认安装到`build/install`目录
- 您可以通过`-DCMAKE_INSTALL_PREFIX=/your/path`自定义安装路径

### 2. **安装目标**

- **可执行文件**：安装到`bin`目录
- **库文件**：安装到`lib`目录

### 3. **头文件安装**

- 安装项目自身的头文件（`include/`目录）
- 安装aubo_sdk的头文件

### 4. **库文件安装**

- 安装aubo_sdk的所有共享库文件（`.so`文件）

### 5. **CMake配置文件安装**

- 安装aubo_sdk的CMake配置文件

## 使用方法

1. **配置和构建**：

   ```bash
   cd /home/li/cxx_ws/aubo_sdk/build
   cmake ..
   make
   ```

2. **安装到默认位置**：

   ```bash
   make install
   ```

   默认安装到：`/home/li/cxx_ws/aubo_sdk/build/install`

3. **安装到自定义位置**：

   ```bash
   cmake -DCMAKE_INSTALL_PREFIX=/usr/local ..
   make
   sudo make install
   ```

4. **查看安装内容**：

   ```bash
   tree build/install/
   ```

安装后，您将获得一个完整的目录结构：

```
install/
├── bin/
│   └── aubo_math
├── include/
│   ├── aubo/
│   ├── aubo_sdk/
│   └── ...其他头文件
└── lib/
    ├── libaubo_sdk.so
    └── ...其他库文件
```

## sample

```bash
# 设置环境变量
export LD_LIBRARY_PATH=/home/vecow/workspaces/install/lib:$LD_LIBRARY_PATH

# 使用自定义位姿（坐标系变换）
./aubo_math -b 0.2,0.5,0.1,1.57,0,0 -c 0.4,1.0,0.7,3.14,0,0

# 显示帮助
./aubo_math --help
```

## aubo_math 接口说明

### 命令行参数

| 短选项 | 长选项 | 说明 | 格式 |
|--------|--------|------|------|
| `-b` | `--base_b` | B点在底座坐标系下的位姿 | `x,y,z,rx,ry,rz` |
| `-c` | `--base_c` | C点在底座坐标系下的位姿 | `x,y,z,rx,ry,rz` |
| `-a` | `--pose_after` | 变换后的位姿 | `x,y,z,rx,ry,rz` |
| `-t` | `--transform` | 变换矩阵（位姿形式） | `x,y,z,rx,ry,rz` |
| `-o` | `--tcp_offset` | TCP偏移量（默认全零） | `x,y,z,rx,ry,rz` |
| `-h` | `--help` | 显示帮助信息 | — |

### 功能一：坐标系变换（`-b` / `-c`）

已知 B、C 两点各自相对于底座坐标系的位姿，计算 C 相对于 B 的位姿。

```bash
./aubo_math -b 0.2,0.5,0.1,1.57,0,0 -c 0.4,1.0,0.7,3.14,0,0
```

**数学关系：**
```
pose_B_C = poseTransInv(poseInverse(pose_base_B), poseInverse(pose_base_C))
```

### 功能二：求变换前的位姿（`-a` / `-t`）

已知变换后的位姿和变换矩阵，反推变换前的位姿。

```bash
# 使用默认 TCP 偏移（全零）
./aubo_math -a 0.4,1.0,0.7,3.14,0,0 -t 0.2,0.5,0.6,1.57,0,0

# 指定 TCP 偏移
./aubo_math -a 0.4,1.0,0.7,3.14,0,0 -t 0.2,0.5,0.6,1.57,0,0 -o 0.1,0.0,0.05,0,0,0
```

**数学关系（含 TCP 偏移补偿）：**
```
# tcp_pose = poseTrans(flange_pose, tcp_offset)

1. pose_after_flange  = poseTransInv(pose_after,         tcp_offset)
2. pose_before_flange = poseTransInv(pose_after_flange,  transform)
3. pose_before        = poseTrans   (pose_before_flange, tcp_offset)
```

程序会同时打印验证结果（正向计算应还原为 `pose_after`）及误差。

### 同时使用两个功能

```bash
./aubo_math \
  -b 0.2,0.5,0.1,1.57,0,0 \
  -c 0.4,1.0,0.7,3.14,0,0 \
  -a 0.4,1.0,0.7,3.14,0,0 \
  -t 0.2,0.5,0.6,1.57,0,0 \
  -o 0.1,0.0,0.05,0,0,0
```
# arm_control
