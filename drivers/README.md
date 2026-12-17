# 接入新硬件

本项目已接入一套 UR5e、Robotiq 2F-85 和双 RealSense 组合。接入清单在[配置模板](../config.example.yaml)的 `integration` 段。安装后在 `config.yaml` 里维护现场配置。新设备先复用已有驱动，协议变化时需要增加 Python 适配器。

| 部件 | 实现 | 接入时需要对齐的行为 |
| --- | --- | --- |
| 机械臂 | [UR5Device](robots/ur5_device.py)、[扩展反馈](robots/extended_telemetry.py) | TCP 位姿的基座系、旋转向量和单位，关节顺序，状态时间，控制权，停止和断开 |
| 夹爪 | [Gripper](grippers/robotiq_gripper.py) | 归一化开合度从 0 开到 1 闭，激活、反馈与故障，取消时停止写入 |
| 相机 | [Camera](cameras/realsense_camera.py)、[角色分配](cameras/discovery.py) | 序列号、时间、帧号、彩色、对齐深度、双红外、内参、畸变和资源释放。当前驱动请求 640×480、30 Hz |
| 工作站 | [Lab](../core/devices.py)、[会话控制](../core/control.py) | 连接、状态归一化、点动、暂停、停止与动作完成反馈。现有 Lab 使用 UR 的主接口、Dashboard、RTDE 和第六关节 |
| 工作站仿真 | [URKinematics](../simulation/kinematics.py)、[生成器](../simulation/generator.py)、[物理引擎](../simulation/engine.py) | URDF、碰撞网格、惯性、关节名与顺序、TCP 链接、手指行程、驱动与配套离线参考位姿 |

1. 在对应子目录实现驱动，更新 [registry.py](registry.py) 中的受支持组合、型号和 [配置校验](../core/settings.py)。YAML 只能选择已接入的驱动。
2. 对非 UR 机械臂，增加相应工作站适配和仿真模型转换逻辑。替换使用 UR 状态字段和运动语义的部分，核对 UI 名称、轴定义和单位。更换相机类型时一并适配枚举、流配置和反馈结构。
3. 用模拟设备覆盖状态缺失、过期、断开、停止、取消和异常退出。核对启动流程不会在观察模式下发送写指令。
4. 运行 `bash doctor.sh` 检查接口和资源。该命令只检查方法可调用性、依赖和本地模型。协议、设备行为和现场几何需要另行验证。

## 来源

四个驱动文件从已有的 RoboLOOP_1_linux 项目 `runtime/integrations/ur5e_workbench` 复制。 [SOURCE.sha256](SOURCE.sha256) 记录复制前的哈希。项目副本使用包内导入、配置化 Modbus 端口、模型路径、相机型号匹配与项目内运动锁，同时允许只读共用已存在的旧锁。

[UR5e 模型](../models/ur5e) 来自本机 WorldBot 的 `assets/ur5e_live`。URDF 中的网格引用已改为相对路径。仿真参考位姿文件 `preview.npz` 只含历史首帧的关节名、关节值、链接名和链接位姿。指套网格为估计值。上述设备、模型和历史标定资料用于已有工作站的迁移，公开发布前需确认各自许可。
