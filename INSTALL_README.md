# Aubo 回放程序安装包说明

本目录包含 `bin/aubo_replay`、`lib/` 和 `config/`。程序会连接机械臂并执行 CSV 轨迹，请在确认现场设备和轨迹文件后启动。

## 从源码编译和安装

需要 CMake 3.16 或更新版本、支持 C++17 的编译器，以及仓库自带的 `aubo_sdk/` 目录。在项目根目录执行：

```bash
cmake -S . -B build
cmake --build build -j2
ctest --test-dir build --output-on-failure
./build/aubo_replay --help
cmake --install build
```

默认安装到 `build/install/`，其中包含 `bin/aubo_replay`、`lib/` 和 `config/`。如需指定安装目录，在配置时使用 `cmake -S . -B build -DCMAKE_INSTALL_PREFIX=/目标路径`。以上测试和 `--help` 命令不连接机械臂。

## 解压与运行环境

在与构建机兼容的 Linux x86_64 主机上，将完整安装包解压到任意目录。不要只复制 `bin/`，运行时还需要 `lib/` 和 `config/`。

```bash
tar -xzf aubo-install.tar.gz
cd install
export LD_LIBRARY_PATH="$PWD/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
./bin/aubo_replay --help
```

以上命令假定压缩包内的顶层目录叫 `install`。如果解压后的目录名不同，进入实际目录即可。`LD_LIBRARY_PATH` 仅对当前 shell 生效；每次打开新终端都需重新设置。若报共享库加载错误，先检查 `lib/libaubo_sdk.so` 是否存在及环境变量是否指向本安装目录。

## 配置文件

- `config/waypoints-is25.csv`：默认轨迹。`execution_index` 和 `execution_total` 定义一次 `MoveX` 下发的点组，例如 `1/2, 2/2`。`type=1` 为笛卡尔直线运动，`type=2` 为六轴关节运动；位置单位为米，角度单位为弧度。每行的 `L1` 至 `L5` 等级列决定速度、加速度和过渡半径，实际数值从 `config/motion.conf` 读取。旧 CSV 中的 `elapsed_ms` 列可保留，但回放不使用该值。
- `config/motion.conf`：整体速率及 L1 至 L5 运动等级表；`speed_fraction=0.2` 允许 `0` 至 `1`。程序启动后设置速率并读回确认，确认成功才执行轨迹。命令行 `--speed-fraction` 优先于此文件。

建议先备份原始 CSV，再替换配置。CSV 表头和列顺序须与随包示例一致；不完整点组、无效数值和混合模式下超过 9 点的点组会在连接机械臂前被拒绝。

## 启动

从安装目录运行，确保相对路径 `config/waypoints-is25.csv` 可用：

```bash
./bin/aubo_replay --csv=config/waypoints-is25.csv --speed-fraction=1.0 --loop=36
```

默认连接 `192.168.192.10:30004`，账号 `aubo`，密码 `123456`。默认采用混合轨迹、循环 1 次，整体速率由配置文件读取。启动时程序检查安全状态、上电并启动机械臂，随后确认整体速率；RPC 和 RTDE 连接在整个回放期间复用。运行中按 `Ctrl+C` 会调用 `StopMotion` 请求机械臂停止。

| 参数 | 作用 |
| --- | --- |
| `--csv=PATH` | 指定轨迹 CSV，默认 `config/waypoints-is25.csv`。 |
| `--mode=blend\|sequential` | 混合轨迹或逐点执行，默认 `blend`。 |
| `--loop=N` | 整份 CSV 重复次数，范围 1 至 1000000，默认 1。 |
| `--speed-fraction=VALUE` | 覆盖整体速率，范围 0 至 1。 |
| `--motion-config=PATH` | 指定整体速率及运动等级配置文件，默认 `config/motion.conf`。 |
| `--ip=ADDRESS`、`--user=NAME`、`--password=VALUE` | 覆盖连接信息。 |
| `--acc=VALUE`、`--vel=VALUE`、`--blend-radius=VALUE` | 路点未提供运动参数时使用的后备值。 |
| `--help` | 显示参数概要。 |

参数也支持空格写法，例如 `--csv config/waypoints-is25.csv`。`--speed-fraction` 覆盖 `--motion-config` 中的数值。

## 日志

日志默认写入当前工作目录的 `logs/aubo_replay/`。如需固定路径：

```bash
export AUBO_REPLAY_LOG_DIR=/path/to/aubo-logs
```

日志包含轨迹组、路点参数、RTDE 状态与告警、执行错误；指定目录须可写。
