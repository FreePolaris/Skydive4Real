# Skydive4Real 🪂

### Chatting Is All You Need

*Bringing Skydive to Real-World Robotic Manipulation on Linux.*

[English](README.md) · [工作站配置](config.example.yaml) · [组件来源与许可](THIRD_PARTY.md)

在 Linux 浏览器中通过前视和腕部两个视角操控 UR5e。可以手动点击操作台，也可以通过 Freefall 让 Skydive 操作同一组按钮。默认启动 UR5e 工作站仿真，另有独立的 Panda 演示。两者安装后均可离线使用。

<img src="docs/assets/ur5e-real.gif" width="100%" alt="UR5e 真机将萝卜放入白色托盘的前视和腕部画面">

**UR5e 真机**夹起萝卜，移到白色托盘上方后松开夹爪。左侧为前视画面，右侧为腕部画面，均为 **4 倍速**回放。

## 首次部署

准备 Linux x86_64、带 venv 和 ensurepip 的 Python 3.11，以及 Git、curl、tar、sha256sum 和 OpenCV 所需的图形库。浏览器需要支持 WebGL。可选的 Freefall 悬浮栏需要本机 Linux 图形桌面。语音输入需要 pacat 和可用的 PulseAudio 或 PipeWire-Pulse 服务。

从 GitHub 获取源码并启动仿真。

```bash
git clone https://github.com/FreePolaris/Skydive4Real.git
cd Skydive4Real
bash install.sh
bash start.sh sim
```

如果使用部署包，将压缩包和同名的 `.sha256` 校验文件放在同一目录，在该目录打开终端。

```bash
sha256sum -c Skydive4Real-v0.1.0-linux-x86_64.tar.gz.sha256
tar -xzf Skydive4Real-v0.1.0-linux-x86_64.tar.gz
cd Skydive4Real
bash install.sh
bash start.sh sim
```

若 Python 3.11 没有加入 PATH，可用 `PYTHON=/path/to/python3.11 bash install.sh` 指定解释器。

第一次安装从 GitHub 和 PyPI 获取依赖，在项目内创建 `.venv/` 并运行离线自检。脚本不使用 sudo，也不修改系统网络和 USB 权限。首次安装会将[配置模板](config.example.yaml)复制为 `config.yaml`。重复安装保留已有配置，升级时可以对照模板补充新字段。

日常运行无需 Node.js、npm、Playwright 或 Rust 工具链。默认安装只提取 Freefall 0.4.2 的主程序、WebRTC 进程、Wayland 助手和许可证，校验后清理本次下载的临时压缩包。已有源码、缓存和登录态会保留。若工作站长期离线，可在安装前复制 `config.example.yaml` 为 `config.yaml` 并设 `skydive.enabled: false`，这样会跳过 Freefall 安装。以后改回 `true` 时重跑 `bash install.sh`。

看到终端打印网址后，在这台电脑打开 [UR5e 仿真操作台](http://127.0.0.1:18764)。确认页眉为 **UR5e simulation**，等待 **Ready**。试着选择位移步长、移动夹爪、切换到 **Rotate** 旋转，或点击 **Reset scene** 回到初始状态。按 Ctrl+C 退出前台服务。

![UR5e 仿真中夹爪抓起方块并放入托盘](docs/assets/ur5e-sim.gif)

*这段 MuJoCo 仿真由浏览器脚本逐次点击按钮完成，每次平移 10 mm。动图加速展示每步完成后的画面，未连接真机或在线智能体。*

## 控制流程

```mermaid
flowchart LR
    User["文字或语音"] --> F["Freefall 悬浮栏"]
    F -->|"共享显示器画面"| D["Skydive"]
    D -->|"鼠标与键盘"| F
    F -->|"Linux 系统输入"| C["浏览器操作台"]
    C -->|"桌面可见画面"| F
    C <-->|"命令与反馈"| S["本地 Python 服务"]
    S <--> M["MuJoCo 仿真"]
    S <--> R["UR5e、Robotiq 与 RealSense"]
```

## 选择运行模式

每个服务只运行一种模式，默认仅监听本机 `127.0.0.1`。下表列出模板端口，修改后以终端输出为准。

| 命令 | 默认端口 | 用途 |
| --- | --- | --- |
| `bash start.sh sim` | 18764 | 根据工作站配置生成 MuJoCo 场景 |
| `bash start.sh panda` | 18765 | 独立的 Panda 浏览器演示 |
| `bash start.sh replay` | 18766 | 读取自备录像，按钮操作只记录到日志 |
| `bash start.sh observe` | 18767 | 占用实际设备并读取反馈，不下发动作 |
| `bash start.sh supervised` | 18768 | 操作员在独立终端逐次确认真实动作 |
| `bash start.sh direct` | 18769 | 直控真机，启动时夹爪可能自动开合，点击即可执行 |

`bash demo.sh start` 可同时启动离线页面，缺录像时自动跳过回放。使用 `bash demo.sh status` 查看地址，`bash demo.sh stop` 停止脚本管理的后台服务。

## 配置工作站

日常只需编辑项目根目录的 **`config.yaml`**。修改后重启对应服务。若需临时指定配置，使用 `bash start.sh sim --config profiles/station.yaml`。`--config` 相对执行命令的目录解析，YAML 内的模型、标定、录像与日志路径相对项目根目录解析。

| 配置段 | 需要确认的内容 |
| --- | --- |
| `robot` | 驱动、型号、控制器 IPv4 地址、TCP 偏移和工作区。`urdf` 和 `preview_pose` 默认按型号选择项目内资源 |
| `gripper` | 驱动、型号、夹爪 IPv4 地址及 Modbus 端口 |
| `cameras` | 前视与腕部的 RealSense 型号、序列号、可选标定文件 |
| `control` | 平移与旋转档位、默认离线模式。无参数启动仅支持 `sim`、`panda`、`replay` |
| `web.ports`、`logging.directory` | 各服务端口和项目内日志位置 |
| `replay` | 私有录像目录以及录制时的相机信息，无录像时保留 `directory: null` |
| `skydive` | 是否安装和启用独立悬浮栏、共享帧率、会话时长和可选的 Planner |
| `integration` | 驱动接入时需要实现的方法，见[硬件接入清单](drivers/README.md) |

当前工作站适配 UR5e、Robotiq 2F-85 和两台 RealSense。相同型号更换设备时修改配置即可。其他协议或机械臂型号需要新增驱动、注册型号并适配运动学和仿真模型。

### 调整仿真场景

在 `config.yaml` 修改 `simulation` 段。以下配置会使用固定种子生成厨房布局。

```yaml
simulation:
  scene: kitchen
  objects: [carrot, bowl]
  randomize: true
  seed: 42
  table:
    size: [1.45, 1.15]
  cameras: {front: auto, wrist: auto}
```

- `scene` 可选 `pick_place`、`kitchen`、`sorting`、`stacking`、`empty`、`custom`。`objects: auto` 使用预设物体，`custom` 需要提供列表，`empty` 固定为空桌。
- 可选物体为 `cube`、`cylinder`、`carrot`、`bowl`、`tray`，最多六个。桌面长宽单位为米。点击 **New layout** 更换布局，**Reset scene** 重置当前布局。
- 仿真不枚举 USB 设备。`auto` 仅在配置的序列号与 TCP 匹配标定时采用对应外参，其他情况使用虚拟视角。`virtual` 强制使用虚拟视角。
- 场景文件在 `logs/<会话>/generated/`。仿真使用估计的指套几何和简化的摩擦、惯性及驱动参数，未覆盖机械臂自碰撞。仿真结果不能证明真实工作站的间隙或抓取效果。

### 接入实际设备

1. 填写 `robot.ip` 和 `gripper.ip`，核对夹爪端口以及示教器上的 TCP。模板的 TCP 偏移用于内置仿真模型，前三项以米为单位，后三项为弧度旋转向量。模板没有附加 XYZ 边界。根据现场安装核对工作区和控制器设置。
2. 运行 `bash doctor.sh --cameras` 枚举设备。推荐将相机序列号写成带引号的字符串，`model: auto`。若两台型号不同且能唯一配对，可以指定型号并保留 `serial: auto`。无法唯一配对时，程序会列出候选设备。
3. 相机空闲时运行 `bash start.sh cameras` 检查 60 对真实帧。该命令会打开相机，不连接机械臂。相机标定可选，未标定时保持 `cameras.directions: null`。若有对应安装的标定结果，可放入 `config/directions.json` 并填写相对路径。更换安装位置后需要重新核对外参。
4. 先用 `observe` 检查反馈，退出后再选择控制模式。同一台机器人同时只保留一个写入控制端。项目使用 `.run/motion.lock`，它无法协调多台电脑或独立副本。仅在需要与旧程序共用已有锁文件时设置 `robot.legacy_lock`，独立工作站保留 `null`。
5. `supervised` 需要交互终端，核对动作后在 15 秒内输入 `RUN <本次确认码>`，输入 `NO` 或等待超时取消。**`direct` 启动可能初始化夹爪，且没有逐次确认。** 在启动前确认工作区和夹爪周围无人、无障碍，现场操作员能随时停止设备。

真机操作时保持控制页面可见。切到后台会暂停接收动作，返回后等待反馈恢复。**Stop** 或 Esc 会请求停止并锁定真机会话，断线也可能锁定。先检查设备状态和日志，确认停稳、排除原因，再退出并重启对应服务。页面停止不能替代现场硬件急停。

## 使用原版 Freefall 悬浮栏

机器人操作台和 [Freefall](https://github.com/colonelpanic8/freefall) 分开运行。操作台负责相机、控制按钮、停止和记录。Freefall 是非官方 Skydive 客户端，负责采集桌面、处理系统键鼠、文字与语音。仅运行操作台不会启动 Freefall。

**连接后会共享实际桌面，Dive 可以操作系统键鼠。** 操作台上可见的 Stop、读数、动作结果、标题和其他可见窗口都可能出现在共享画面里。建议使用专用桌面，先关闭无关窗口和通知。在线会话使用账号额度。原版悬浮栏不依赖浏览器授权录屏或麦克风。

1. 在项目目录的第一个终端启动所需模式，例如 `bash start.sh sim`，打开 [仿真操作台](http://127.0.0.1:18764)。真机模式请先阅读上面的设备接入说明。
2. 在同一台电脑的图形桌面打开第二个终端，进入项目目录。运行以下命令打开独立悬浮栏。

   ```bash
   bash freefall.sh panel
   ```

3. 已在本项目登录过的账号可沿用。首次使用可点击 **Sign in**，也可先运行 `bash freefall.sh login`。登录态保存在项目的 `.run/state/`，请勿分发。
4. 将操作台放在要共享的显示器上。X11 默认采集主屏，Wayland 下按桌面授权提示选择。把悬浮栏放在不遮挡相机、动作按钮和 Stop 的位置。需要语音时先打开悬浮栏的麦克风，再点 **Connect**。启动脚本默认关闭麦克风和唤醒词。以文字模式连接后想启用语音，请打开麦克风并重新连接。
5. 在悬浮栏输入任务。Dive 的系统鼠标点击和人工点击使用同一套网页按钮。项目不附加任务提示词，不生成第二张共享画面，也不转发点击。保持真机控制页可见。

| 停止哪个部分 | 操作 |
| --- | --- |
| Skydive 共享和远端输入 | 点击悬浮栏的 **Stop**。已经下发的机械臂动作可能继续执行 |
| 机械臂操作台 | 点击网页 **Stop** 或在网页有键盘焦点时按 **Esc**。真机会话将锁定。请另行断开悬浮栏，网页无法结束桌面共享 |

Freefall 的 **Settings** 和 **Log** 位于悬浮栏展开菜单。原版设置保存在项目的 `.run/config/freefall/`。默认手动连接，如自行开启 **Auto-connect**，后续打开悬浮栏可能会立即连接。项目启动参数按 `config.yaml` 设置 `share_fps`、`timeout_seconds` 和 `planner`。Planner 默认关闭，启用后会额外使用账号额度。修改这些参数后重启悬浮栏即可。

## 自检和排查

| 现象或需求 | 操作 |
| --- | --- |
| 检查本地环境 | `bash doctor.sh` 检查配置、驱动接口、模型和依赖。`bash install.sh --verify` 额外核对依赖版本和二进制文件，均不会连接机器人或云端 |
| 页面打不开 | 检查终端输出。端口冲突时可用 `bash start.sh sim --port 18800` 临时改端口，并使用打印的网址 |
| 真机提示缺少 IP | 打开启动时打印的配置文件，补齐两个地址。只使用离线模式时可保持 `null` |
| 前视方向栏未显示 | 操作台只在能计算有效方向时显示箭头。核对相机序列号、TCP 和标定文件。若有原始采集帧，执行 `.venv/bin/python scripts/check_directions.py --captures path/to/captures` 复查历史投影 |
| Dive 连接失败或画面静止 | 打开悬浮栏 **Log** 查看登录、显示器授权和连接状态。核对所选屏幕以及网页底部相机帧号。操作台的 `events.jsonl` 只记录设备和网页事件 |
| 开发回归 | 安装 Node.js 20.11+、npm、Xvfb 和 xauth 后执行 `bash install.sh --dev`，再用默认模板运行 `bash check.sh`。结束后执行 `bash demo.sh stop` |

## 迁移到另一台电脑

在项目根目录执行 `bash scripts/package.sh`，将 `dist/Skydive4Real-v0.1.0-linux-x86_64.tar.gz` 和 `dist/Skydive4Real-v0.1.0-linux-x86_64.tar.gz.sha256` 一起复制到新电脑，按首次部署步骤安装。归档只携带通用配置模板，排除本机配置、相机标定、登录态、录像、历史日志和虚拟环境。新工作站需要独立设置设备参数。

[运行时安装脚本](scripts/freefall-runtime.sh)固定 Freefall 的版本和文件哈希。[Panda 演示](https://github.com/619lyz/skydive-in-robotics)的 Three.js 资源也用于 UR5e 仿真。Python 依赖见 [requirements.lock](requirements.lock)，模型和驱动来源见[接入说明](drivers/README.md)。项目整体许可尚未选定，公开分发前请核对[组件来源与许可](THIRD_PARTY.md)。

## 维护和测试

- `bash install.sh --verify` 离线校验运行环境。追加 `--dev` 可同时核对浏览器自动化依赖。
- `bash scripts/freefall-dev.sh demo` 在测试显示器中运行 Freefall 离线演示。开发脚本的 `sandbox` 会使用在线额度。
- `bash start.sh panda` 保留独立的 Panda 浏览器演示。开发用的 `scripts/panda_trial.sh` 仍使用隔离的 Xvfb 和 Tk，独立于日常操作台和桌面悬浮栏。
