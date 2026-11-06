# 桁架对准模块 · 独立迁移包

本包用于识别桁架 ArUco 小码，并计算车辆正对目标横梁中间、车头实体边缘留指定间隙的停车位姿。

**当前交付范围是识别与停车位姿预览。尚未接入导航完成后的底盘接管、速度控制和闭环对准，也不包含相机/雷达联合外参求解器。** 之前未完成的相机到底盘外参、车头外伸距离和实物码安装位姿继续保留为空。

包内只有两个 ROS 2 包：`truss_alignment` 和所需的 `aruco_msgs`。不依赖 Go2、Unitree、FAR、导航工作区、原来的服务器目录或 conda 环境。迁移的是源码，新机器上重新编译。

## 文件与配置

```text
src/truss_alignment/config/truss_alignment.yaml  主参数：修改此文件
src/truss_alignment/config/camera.yaml           内参：更换相机后替换此文件
src/truss_alignment/config/fastdds_large_data.xml
src/truss_alignment/                            相机、识别、几何计算节点
src/aruco_msgs/                                 消息定义
scripts/build.sh                                独立编译
scripts/run.sh                                  启动；可指定其他 YAML
scripts/test_offline.sh                         无 ROS/相机的参数与几何测试
tests/ros_smoke.py                              合成图像 ROS 集成测试
VALIDATION.md                                   本次验证结果与边界
```

主 YAML 中的内参、DDS 文件路径相对于**这份 YAML 所在目录**解析，可以移动整个文件夹，也可使用绝对路径。更改主 YAML 后重新启动即可，使用下面的 `run.sh` 时无须重新编译。若直接使用 `ros2 launch` 的默认配置，默认读取安装目录的副本；建议显式传入正在编辑的 YAML。

## 新机器安装与编译

目标环境为 Linux + ROS 2 + Python 3，推荐使用该 ROS 发行版配套的系统 Python。先安装目标发行版，再在一个新终端中仅加载该 ROS 环境。例如 Humble：

```bash
source /opt/ros/humble/setup.bash
# 已有 Foxy 的 NX 可加载 /opt/ros/foxy/setup.bash；本次独立包验证见 VALIDATION.md。
cd /你的目录/truss_alignment_portable

# 若这些工具尚未安装：
sudo apt-get install python3-colcon-common-extensions python3-rosdep \
  python3-opencv python3-numpy python3-yaml

# rosdep 已初始化时，安装 package.xml 声明的其余依赖：
rosdep install --from-paths src --ignore-src -r -y --rosdistro "$ROS_DISTRO"
./scripts/build.sh
```

OpenCV 必须包含 `cv2.aruco`。可检查：

```bash
python3 -c 'import cv2; print(cv2.__version__, hasattr(cv2, "aruco"))'
```

## 两种相机接入方式

**直接打开 USB/UVC 相机**：主 YAML 设置 `camera.enabled: true`，按设备修改 `camera.device`、`fourcc`、`fps`，并将真实内参放入 `camera.calibration_file`。默认 `/dev/video0` 只是迁移模板，需要选择彩色采集接口；推荐使用 `/dev/v4l/by-id/...` 的稳定名称。

内参模板保留用户此前提供的 1920×1080 标定数据，不能默认用于另一台相机。节点按照内参分辨率采集，遇到分辨率不符不会发布错误标定的图像。UVC 时间戳取读取完成时刻，不是硬件曝光同步时间戳。

**接收已有相机节点**：设置 `camera.enabled: false`，把 `topics.image`、`topics.camera_info` 和 `frames.camera` 改成外部相机使用的名称。模块不会打开相机设备，也不读取本地内参文件，而是使用外部 `CameraInfo`。输入为原始未去畸变图像及其 K/D 参数，支持 `plumb_bob`、`rational_polynomial`；图像与内参的分辨率和 frame 必须一致。

## 启动与检查

```bash
./scripts/run.sh
# 或指定其他设备配置（有空格的路径也支持）：
./scripts/run.sh /你的配置目录/truss_alignment.yaml
```

也可以只把 `src/` 下两个包复制到自己的 ROS 2 工作区，编译并加载后运行：

```bash
ros2 launch truss_alignment preview.launch.py config:=/你的配置目录/truss_alignment.yaml
```

主 YAML 的参数分组：

| 参数 | 含义 |
|---|---|
| `dictionary` | 完整 OpenCV 字典名，默认 `DICT_4X4_50` |
| `marker_size` / `marker_sizes` | 统一小码边长 / 按 ID 覆盖边长，单位米 |
| `marker_xyzrpy` | 目标 ID 列表及各码在桁架坐标系的六维安装位姿 |
| `body_from_camera_xyzrpy` | 相机光学坐标系相对底盘旋转中心的位姿 |
| `front_extent` | 底盘旋转中心到车头最前实体边缘的距离 |
| `clearance` | 车头实体边缘到桁架最近前表面的间隙，默认 0.10 m |
| `max_reprojection_error` | 检测位姿允许的重投影误差，像素 |
| `observation_timeout` | 允许的图像年龄，秒 |
| `translation_agreement` / `rotation_agreement_deg` | 多个码推算桁架位姿时的位置/角度差异上限 |
| `status_period` | 状态检查周期，秒 |
| `camera` | 是否启动 UVC、设备、内参文件、帧率与像素格式 |
| `frames` / `topics` | 坐标系名与全部输入输出话题 |
| `detector` | 角点细化、标注图、坐标轴长度、是否发布标记 TF |
| `use_sim_time` | 使用外部 `/clock` 回放时启用，需关闭本包 UVC 采集 |
| `dds_profile` | 大图像 Fast DDS 配置文件；用其他 DDS/统一配置时设为 null |

所有长度为米。`xyzrpy` 顺序是 `[x, y, z, roll, pitch, yaw]`，后三项为**弧度**；只有名称明确为 `rotation_agreement_deg` 的参数使用角度。参数当前不支持热加载。

无需 ROS 和相机也能先检查 YAML：

```bash
PYTHONPATH=src/truss_alignment python3 -m truss_alignment.config \
  src/truss_alignment/config/truss_alignment.yaml
```

在加载了 `install/local_setup.bash` 的另一终端查看：

```bash
ros2 topic echo /truss_alignment/status
ros2 topic echo /truss_alignment/target_pose
```

若改了话题名，以上命令使用新名字。`/truss/debug_image` 可用图像查看器显示码和坐标轴。

## 几何约定与接口

- 底盘 frame：X 向前、Y 向左、Z 向上，原点在底盘旋转中心。
- 相机 optical frame：X 向右、Y 向下、Z 向前。
- 桁架 frame：原点是目标横梁中线与最近前表面对应的地面位置，X 从桁架向外指，Z 向上，Y 满足右手系。
- `marker_xyzrpy` 采用检测器的 ArUco 坐标定义：原点在码中心，X 沿规范码的上边向右、Y 向上、Z 从贴码面向外。各个面上的码需要独立测量朝向，不能当作共面板。

```text
T_body_truss = T_body_camera × T_camera_marker × inverse(T_truss_marker)
T_body_target = T_body_truss × T_truss_target
```

停车位姿在桁架系中为 `x = front_extent + clearance, y = 0, yaw = π`。因此 10 cm 是车头边缘间隙，而非底盘中心距离。

几何尚未补齐时，程序持续输出可见 ID，并在 `/truss_alignment/status` 中显示 `WAIT_GEOMETRY` 和缺失项。几何齐备且检测有效时发布 `geometry_msgs/PoseStamped` 到目标话题，并给出 `TARGET_COMPUTED`、前后/左右/偏航误差。目标使用原图时间戳，frame 是配置的底盘坐标系。

这些是每次观测时刻的相对目标，后续控制器必须检查时间戳。无新图像时变为 `WAIT_FRESH_MARKERS`；几何或检测不一致时不继续发布新目标。手机照片只能用于确认 ID，不能直接套用本相机内参算实际距离。

导航状态话题是可选的 JSON `std_msgs/String`，仅用于状态显示；设 `navigation_status: ''` 可关闭订阅。本包始终不发布速度。接入实际闭环时，还需完成相机/底盘协同标定和导航与对准的控制权交接。

## 测试

```bash
./scripts/test_offline.sh
source install/local_setup.bash
# 必须使用没有机器人的独立 ROS domain：
ROS_DOMAIN_ID=212 python3 tests/ros_smoke.py
```

ROS 测试仅发布合成相机图像，检查安装后的 launch、非默认话题/坐标系、按 ID 配置尺寸、目标计算和过期观测处理，不启动 UVC 或底盘。
