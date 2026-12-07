# Fiducial Docking · 基于视觉标记的停车位姿估计

输入相机图像、相机内参和标记在工件上的安装位姿，输出车辆正对目标时应处的位置和朝向。桁架是随库提供的参考工件。更换为其他工件时，要先定义目标参考面，测量各标记相对它的位置，并核对当前几何模型是否适用。

这个独立 ROS 2 工作区提供**检测和停车目标预览**。`/truss_alignment/target_pose` 是供上层消费的位姿，底盘闭环精调由系统集成层执行。

| 源码 | 职责 |
|---|---|
| [aruco_msgs](src/aruco_msgs) | 标记 ID、检测结果及数组消息 |
| [truss_alignment](src/truss_alignment/truss_alignment) | 读图、校验标定、检测 ArUco、变换到车体坐标系、计算停车位姿 |
| [配置目录](src/truss_alignment/config) | 相机来源、话题、坐标系、标记模型、车头外伸量和停车间隙 |
| [离线测试与 ROS 冒烟测试](tests) | 合成标记、几何方向、目标间隙、缺失参数及观测新鲜度 |

## 快速验证

在仓库根目录、已安装 NumPy 和 PyYAML 的 Python 环境中检查参数和停车几何。测试不打开相机。

```bash
bash scripts/test_offline.sh
```

在 Linux ROS 2 工作区运行预览前，安装 colcon、含 `cv2.aruco` 的 OpenCV 及 `package.xml` 声明的依赖。下面使用已有编译记录的 Humble 环境。

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y --rosdistro "$ROS_DISTRO"
bash scripts/build.sh
bash scripts/run.sh src/truss_alignment/config/truss_alignment.yaml
```

## 接入自己的相机与目标

1. **相机输入。** 使用 USB/UVC 时配置设备、分辨率及内参文件。接收已有 ROS 相机时设置 `camera.enabled: false`，指定图像与 `CameraInfo` 话题，核对图像尺寸和 optical frame。
2. **安装几何。** 在[主配置](src/truss_alignment/config/truss_alignment.yaml)填写相机到底盘的变换、标记字典、对应 ID 和尺寸、标记安装位姿、车头外伸量及期望间隙。停车间隙按车头实体边缘计。相机光学轴和底盘轴方向不同，六个零不能代替未测外参。
3. **观察结果。** 查看 `/truss/detections`、`/truss_alignment/status`、`/truss_alignment/target_pose`。能识别 ID 但一直 `WAIT_GEOMETRY` 时，应检查安装几何。`WAIT_FRESH_MARKERS` 表示当前没有足够新鲜的观测。

完整参数、外部相机接入示例及调试步骤见[模块手册](README_CN.md)。历史验证使用 Linux ARM64、ROS 2 Humble 和合成图像，记录包含缺少几何、内参与图像不匹配、图像中断等场景。[验证记录](VALIDATION.md)

配套仓库提供[机器人系统集成](https://github.com/XuYang-06/field-robotics-stack-public)与[移动导航](https://github.com/XuYang-06/field-robot-navigation-public)。组件授权见 [NOTICE](NOTICE)、[Apache 2.0](LICENSE.APACHE-2.0) 和 [MIT](LICENSE.MIT)。
