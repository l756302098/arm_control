# Install

## 现场轨迹回放（aubo_replay）

`aubo_replay` 是独立的 C++ `main` 程序，仅链接本仓库自带的 Aubo SDK，不依赖 locomotion 或 OpenMindOS。`include/aubo_plugin.h` 暴露移植后的 `AuboPlugin::MoveX` 接口；回放程序只通过该接口下发轨迹。CSV 中 `type=1` 使用位姿执行 `moveLine`，`type=2` 使用六轴关节角执行 `moveJoint`。位姿单位为米/弧度，关节角单位为弧度。

代码按职责划分：`src/aubo_replay.cpp` 负责启动、信号与循环；`src/replay_config.cpp` 解析参数和整体速率配置；`src/waypoint_csv.cpp` 解析和校验轨迹分组；`src/aubo_plugin.cpp` 维护上电、RPC/RTDE 会话及停机；`src/aubo_plugin_motion.cpp` 实现 `MoveX` 下发和完成等待。修改 CSV 解析后可运行 `ctest --test-dir build --output-on-failure`，无需连接机械臂。

这是面向 CSV 回放的独立接口子集，并非 locomotion 原插件的完整移植：它没有 `ServerBase` 参数系统。CSV 中 `execution_index/execution_total` 定义一次下发的完整轨迹组，例如 `1/2, 2/2` 和 `1/4, 2/4, 3/4, 4/4` 是两组；程序分别调用一次 `MoveX`，不会混合相邻组。`vel_ratio`、`acc_ratio`、`blend_ratio` 三列由现场 `bt_debug.log` 对应的 `MoveX` 指令提取，格式为 `L1` 至 `L5`。CSV 每个路点还包含数值列 `vel`、`acc`、`blend`，它们由对应的等级和原始现场配置换算得到；`type=1` 使用 `line_vel_list`、`line_acc_list`、`line_blend_radius_list`，`type=2` 使用对应的 `joint_*` 数组。真机下发直接使用每行绑定的数值。默认对多点组使用混合轨迹，单点组逐点执行；`--mode sequential` 则对所有组逐点执行。混合组最多 9 点，超出会报错。RTDE 订阅 `R1_message`、`line_number` 和机器人/安全/运行状态；控制器消息与安全状态变化会打印到标准错误输出，故障或安全状态异常会中止回放。

```bash
cmake -S . -B build
cmake --build build -j2
./build/aubo_replay --csv=config/waypoints-is25.csv --speed-fraction=0.2
./build/aubo_replay --mode=sequential --csv=config/waypoints-is25.csv
./build/aubo_replay --csv=config/waypoints-is25.csv --loop=30
```

程序启动后直接连接并执行机械臂轨迹，默认 CSV 为 `config/waypoints-is25.csv`，默认 IP 为 `192.168.192.10`、用户为 `aubo`、密码为 `123456`；可通过 `--csv`、`--ip`、`--user`、`--password` 覆盖。CSV 不需要 `elapsed_ms` 列；旧文件含此列时会忽略其值。执行顺序由 CSV 行序和 `execution_index/execution_total` 分组决定。

`--loop=N` 将整份 CSV 重复执行 N 次（默认 1 次，支持 1 至 1000000）。每轮从第一组重新开始；任一组失败或收到 `Ctrl+C` 即停止后续循环。整体速度比例只在开始时设置并读回一次。

RPC 在启动时连接并登录一次，RTDE 在首次运动前连接并订阅一次；所有分组和循环复用同一会话，程序结束时统一登出并断开。

整体速度比例从 `config/speed_fraction.conf` 读取，默认 `0.2`，范围为 `0` 至 `1`。可用 `--speed-fraction VALUE` 覆盖，或用 `--speed-config PATH` 指定其他配置文件。程序先校验 CSV，再参照 locomotion 流程检查安全状态、上电并启动至 Running；随后调用 `setSpeedFraction` 和 `getSpeedFraction` 读回。两者误差超过 `0.001` 或两秒内未确认时会报错退出。混合模式等待每组完成；`--mode sequential` 等待每个点完成。

运行中按 `Ctrl+C` 会请求停止。程序在运动循环中检测 `SIGINT`，调用移植的 `AuboPlugin::StopMotion`，按原 locomotion 的做法使用机器人关节最大加速度执行 `stopJoint`，并在轨迹队列清空且机械臂稳定后退出。若停止指令或确认失败，错误会写入日志并返回非零状态。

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

export LD_LIBRARY_PATH=/home/vecow/workspace/lyl/install/lib:$LD_LIBRARY_PATH


# 使用自定义位姿（坐标系变换）
./aubo_math -b 0.2,0.5,0.1,1.57,0,0 -c 0.4,1.0,0.7,3.14,0,0

# 显示帮助
./aubo_math --help
```

## aubo_math 接口说明

不带参数运行 `./aubo_math` 时，仅查询并打印当前关节角 `joint positions` 和 TCP 笛卡尔位姿 `tcp pose`；指定变换参数或 YAML 文件时执行对应计算。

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
