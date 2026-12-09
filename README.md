# genisys_vision_calibration

genisys 机械臂手眼标定（Eye-in-Hand / TSAI），标定 **法兰与相机之间** 的固定变换。

## 标定目标

相机固定在法兰（末端）上。程序输出的 `T_result` 是：

- **相机坐标系 → 法兰坐标系** 的变换，即 `T_cam2flange`（`T_flange←cam`）；
- `p_flange = T_result @ p_cam`；
- 需要反向（法兰 → 相机）时取 `np.linalg.inv(T_result)`。

采样流程：

- 订阅 `/genisys/flange_pose`，作为每个样本的 `T_gripper2base`；
- 用 `MoveJPose` 遍历预设点位，订阅 `/genisys/task_context` 判断运动完成；
- ArUco 提供 `T_marker2cam`；
- 多组 `(T_gripper2base, T_marker2cam)` 求解，结果保存到
  `calibration.save_path` 指定的文件（相对项目根目录或绝对路径）。

注意：采样使用的是法兰位姿 `/genisys/flange_pose`，不是 TCP；因此标定结果是相机与法兰之间的变换。

## 环境配置

### 安装 ROS2

> 仅支持 humble 和 jazzy

根据指引安装 ROS2

```bash
wget http://fishros.com/install -O fishros && . fishros
```

### uv 环境

- 安装 uv

```bash
curl -LsSf https://astral.sh/uv/install.sh | sh
```

- 配置环境

```bash
uv sync --no-dev
```

- 激活环境

```bash
source ./.venv/bin/activate
```

### ROS Message

首次使用或同步新版协议后，重新构建 `genisys_msgs`：

```bash
./protocols/build_genisys_msgs.sh
```

### protobuf

- 首次使用前生成 protobuf Python 模块：

```bash
./protocols/gen_python_proto.sh
```

## 启动

```bash
./start_hand_eye.sh ./cfg/hand_eye_cfg.yaml
```

运行模式：

| mode | 行为 |
|:---|:---|
| `normal` | 走位 + ArUco 识别 + 采样 + 求解保存 |
| `motion_only` | 只走预设点位，不采样、不求解 |

## 配置参数

配置文件：`cfg/hand_eye_cfg.yaml`。

| 参数 | 含义 | 当前/示例 |
|:---|:---|:---|
| `rpc_url` | genisys 运动 RPC（net_plugin HTTP） | `http://127.0.0.1:50080` |
| `rpc_timeout_s` | HTTP 请求超时，秒 | `30` |
| `sub_flange_pose_topic` | 法兰位姿话题，作为 `T_gripper2base` | `/genisys/flange_pose` |
| `sub_task_context_topic` | 运动完成状态话题 | `/genisys/task_context` |
| `mode` | 运行模式：`normal` / `motion_only` | `motion_only` |
| `camera.type` | 相机驱动类型 | `orbbec_gemini305` |
| `camera.color_width` / `color_height` | 彩色图分辨率 | `848 × 530` |
| `camera.fps` | 采集帧率 | `30` |
| `calibration.aruco.marker_length_m` | ArUco 黑框外沿边长，米 | `0.1` |
| `calibration.aruco.dict_id` | OpenCV ArUco 字典 ID | `0`（`DICT_4X4_50`） |
| `calibration.aruco.target_marker_id` | 只检测该 ID；不填/null 则取最近的标记 | `0` |
| `calibration.hand_eye_method` | OpenCV 手眼求解方法 | `TSAI` |

## 手眼标定位姿生成

使用手眼标定位姿生成脚本需要打开 uv 的 dev 依赖：

```bash
uv sync
```

修改`script/example_cfg.yaml`配置参数：

- urdf：机械臂的 urdf 文件路径
- center：中心位姿（一个能看清标定板的位姿），xyz位置(m)和ZYX欧拉角(deg)
- tcp_offset：tcp的偏移，xyz位置(m)和ZYX欧拉角(deg)
- output：输出文件路径

```yaml
urdf: urdf/Geniarm-v1.1.5.urdf
center: [0.27, 0.0, 0.31, 17.188733854, 31.512678732, 0.0]
tcp_offset: [0, 0, 0.14, -90, -90, 0]
output: geniarm_calib_poses.py
```

运行脚本：

```
cd ./script/ 
python ./generate_calib_poses.py ./example_cfg.yaml
```

将生成的文件重命名为`calib_poses.py`，替换掉`modules/calib_poses.py`即可。
