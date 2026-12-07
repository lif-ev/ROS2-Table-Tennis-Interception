# ROS 2 乒乓球自主拦截

[English](README.md) · [复现步骤](docs/reproduce.md)

固定 RGB-D 相机观测直径 40 mm 的乒乓球，ROS 2 节点估计首次触桌位置和越网后的拦截点，驱动 Y/Z 滑轨上的挡板与球发生物理接触。项目在 Gazebo Harmonic 中实现并验证，目标是触球。

![真实 Gazebo 仿真中，滑轨随预测目标运动、触球并回中](docs/media/interception-demo.gif)

*动图由已归档的仿真相机帧慢放制成。接触日志记录碰撞发生在 0.877 s，前后相机帧分别为 0.833 s 和 0.897 s。*

## 快速开始

在 **Ubuntu 24.04 的 Bash** 中运行。Windows 用户打开 WSL2 的 Ubuntu 终端，将仓库克隆到 Linux 主目录。图形演示需要 WSLg。首次运行按英文 README 安装依赖、克隆并编译，环境为 ROS 2 Jazzy 和 Gazebo Harmonic。[完整安装与编译命令](README.md#build-and-run)

编译完成后，在仓库根目录运行：

```bash
bash tools/demo_robot.sh play
```

命令会打开 Gazebo 和 RViz，演示一次抛球、越网、触球和滑轨回中。终端出现 `Flight complete` 后按回车关闭窗口并查看碰撞摘要。记录保存在 `results/stage10/demo_*`。将 `play` 改成 `pause` 可按提示用回车分步查看。如果只想从终端确认触球，可运行[单工况检查](docs/reproduce.md#check-one-trial)。

## 场景与数据流

![球台世界坐标系、固定拦截平面和双轴滑轨](docs/media/coordinates.svg)

世界坐标系 `hw4_table_tennis` 的原点在球台中心正下方的地面上。X 沿桌长指向滑轨，Y 沿桌宽，Z 向上。桌面高度为 0.760 m。整机数学拦截平面为 **X = 0.900 m**，挡板正面为 **X = 0.920 m**，两者相隔一个球半径。

```mermaid
flowchart LR
  RGB["Gazebo RGB-D 相机"] -->|"桥接 RGB、深度、内参"| V["视觉定位"]
  V -->|"三维球心"| L["首次落点预测"]
  V -->|"三维球心"| I["A/B 拦截预测"]
  I -->|"A/B 锁定事件"| C["挡板控制"]
  C -->|"Y/Z 速度指令"| G["Gazebo 双轴滑轨"]
  G -->|"JointState 关节反馈"| C
  I -->|"轨迹与拦截标记"| R["RViz"]
  V -->|"视觉球心标记"| R
```

- **视觉定位**使用 HSV 分割与轮廓筛选检测球，借助内参和深度反投影，再沿视线补偿一个球半径，并用外参转换到世界坐标。
- **两阶段预测**用最小二乘拟合飞行轨迹。A 在反弹前估算首次触桌及反弹后的拦截点。B 用反弹越网后的视觉观测重新拟合，通过相同的抛球编号修正 A 的目标。
- **闭环控制**将世界坐标 Y/Z 换算为直线关节目标，通过关节反馈调节两轴速度，对速度和加速度限幅，触球任务完成后回中。实际 ROS 2 话题见[英文数据流](README.md#ros-2-data-flow)。

[Gazebo 场景](docs/media/gazebo-scene.png) · [RGB-D 球心检测](docs/media/vision-detection.png) · [HSV 掩膜](docs/media/vision-mask.png)

## 构型选型

| 方案 | 实测结果与任务适应性 |
| --- | --- |
| TurtleBot3 Burger 搭载挡板 | 0.77 s 实测直行 0.143 m，最偏测试场景约需 0.45 m 横移。该构型挡板高度固定，差速底盘横向调整需转向。 |
| Y/Z 双轴滑轨 | 两组独立目标分别在 0.395 s 和 0.539 s 内达到容差。拦截面 X 固定，可直接控制 Y、Z，并主动调节挡板高度。 |

## 实验结果

| 实验 | 指标 |
| --- | --- |
| 动态三维定位 | 25/26 帧有效，平均误差 **1.085 mm** |
| 首次落点预测 | 10 次常规试验平均水平误差 **1.161 mm** |
| 独立 A 预测 | 平均三维拦截误差 **7.70 mm**，平均提前 **0.684 s** |
| 独立 B 修正 | 平均三维拦截误差 **0.99 mm**，平均提前 **0.236 s** |
| 整机固定平面触球 | **12/12** 次常规试验触球 |
| 整机响应 | 从 A 事件发布到关节实际运动，平均 **28.083 ms** |

A/B 平均值来自六组独立仿真工况。提前量等于 Gazebo 真值越过虚拟平面的时刻减去 ROS 事件发布时间。下图是其中 **X = 0.800 m** 的单次工况。整机触球采用 **X = 0.900 m**。在线预测使用视觉数据，物理接触和真实姿态由独立评测记录。此处数值均为简化碰撞模型下的仿真结果。

![左侧为完整 X–Z 轨迹，右侧为同工况的 Y–Z 拦截误差放大图](docs/media/ab-interception.png)

## 目录与复现资料

独立 A/B 评测和批量复现实验见[复现说明](docs/reproduce.md)。

| 路径 | 用途 |
| --- | --- |
| [src/](src/) | 视觉、首次落点、拦截与挡板控制四个 ROS 2 包及自定义消息 |
| [worlds/](worlds/) · [models/](models/) · [config/](config/) | 仿真世界、选型对比模型、桥接与可视化配置 |
| [tools/](tools/) | 编译后的演示、评测、建模及绘图入口 |
| [experiments/](experiments/) · [docs/](docs/) | 实验记录、复现实验说明和演示素材 |

项目采用 [Apache-2.0](LICENSE)，复用资源及出处见[第三方声明](THIRD_PARTY.md)。ChatGPT 辅助方案讨论和原理学习，Codex 辅助实现、排障、验证和发布整理。
