# face_detection

这是一个用于地平线 RDK/tros.b + 幻尔 OriginMan 机器狗的人脸追踪、手势控制和基础动作模仿 ROS 2 功能包。

## 功能组成

- 地平线官方人脸关键点检测 pipeline
- 地平线官方手势/人体融合检测 pipeline，可选开启
- `face_perception_node`：提取最大人脸，发布平滑后的人脸中心和尺寸
- `robot_control_node`：统一管理云台 PWM、底盘动作组、手臂总线舵机和串口锁

## 人脸追踪链路

`face_perception_node` 订阅：

```bash
/hobot_face_landmarks_detection
```

发布：

```bash
/target_info
```

消息类型：

```bash
geometry_msgs/msg/Point32
```

字段含义：

- `x`：人脸中心点 x 坐标
- `y`：人脸中心点 y 坐标
- `z`：人脸尺寸，使用检测框最大边长，作为距离参考

`robot_control_node` 根据 `/target_info` 控制云台跟踪，并根据人脸尺寸触发动作：

- 太近：`back_fast`
- 太远：`go_forward`
- 居中锁定：`bow`
- 丢失目标：先云台扫描，再底盘转身搜索

## 基础动作模仿链路

模仿模式参考 `originman_action_imitation` demo，但硬件控制层已经改成 Python ROS 2，并统一纳入 `robot_control_node` 的串口锁。

`robot_control_node` 订阅：

```bash
/tros_perc_fusion
```

手势逻辑：

- `OK` 连续识别超过 3 次：开启模仿控制
- `Palm`：进入手臂模仿模式
- `ThumbLeft`：触发 `right_move_10`
- `ThumbRight`：触发 `left_move_10`
- `Stop`：切换 18 号总线舵机到停止姿态
- `Good` / `Awesome` 连续识别超过 10 次：退出模仿控制并执行 `bow`

手臂模仿会使用人体关键点计算手臂在画面平面内的角度，并映射到 OriginMan 手臂总线舵机：

- 右臂：6、7 号总线舵机
- 左臂：14、15 号总线舵机
- 模式/夹爪相关：18 号总线舵机

当前版本不再包含“前后伸手伪深度模仿”，也不会控制 8、16 号肩部前后转向关节。

## 安全复位协议

机器狗拥有大量总线舵机，普通 `stand` 动作会带来较大的瞬时电流冲击，可能导致主板断电重启。

本功能包强制使用硬件软启动/安全降落逻辑：

- 开机初始化：只使用 `stand_slow`
- Ctrl+C 退出：先停止当前动作组，再使用 `stand_slow` 复位
- `stand_slow` 执行后阻塞等待 2.5 秒，确保动作完成再释放串口总线
- 退出前会将云台 PWM 回正到 `1500`
- 退出前会将 6、7、14、15、18 号总线舵机回到 `500`

禁止在初始化或退出复位逻辑中使用普通 `stand`。

## 构建方法

本功能包部署位置：

```bash
/userdata/dev_ws/src/face_detection
```

在 RDK 上构建：

```bash
source /opt/tros/humble/setup.bash
cd /userdata/dev_ws
colcon build --packages-select face_detection
source install/setup.bash
```

## 启动人脸追踪

默认 USB 摄像头：

```bash
ros2 launch face_detection face_tracking.launch.py
```

使用 MIPI 摄像头：

```bash
ros2 launch face_detection face_tracking.launch.py camera_type:=mipi
```

## 启动动作模仿

建议模仿模式单独启动，避免人脸 pipeline 和手势融合 pipeline 同时抢摄像头资源：

```bash
ros2 launch face_detection face_tracking.launch.py enable_face:=false enable_imitation:=true
```

启动后，用 `OK` 手势开启控制，再用 `Palm` 手势进入手臂模仿模式。

如果你确认两个官方 pipeline 可以共存，也可以同时开启：

```bash
ros2 launch face_detection face_tracking.launch.py enable_face:=true enable_imitation:=true
```

需要排查模仿链路时，可以打开调试日志：

```bash
ros2 launch face_detection face_tracking.launch.py enable_face:=false enable_imitation:=true mimic_debug:=true
```

## 启动前置动作

总 launch 会自动执行：

```bash
systemctl stop originman.service
```

这样可以避免官方后台服务占用摄像头、串口等硬件资源。

总 launch 还会自动准备配置目录：

- `mono2d_body_detection/config`
- `hand_lmk_detection/config`
- `hand_gesture_detection/config`

## 从 Windows 部署到 RDK

在 Windows PowerShell 中执行：

```powershell
cd E:\小型人形机器人项目\自己的代码文件\face_detection
.\deploy_to_rdk.ps1 -Build
```

脚本默认部署到：

```bash
root@192.168.127.10:/userdata/dev_ws/src/face_detection
```

## 常用调试命令

查看节点：

```bash
ros2 node list
```

查看话题：

```bash
ros2 topic list
```

查看人脸追踪输出：

```bash
ros2 topic echo /target_info
```

查看手势/人体融合输出：

```bash
ros2 topic echo /tros_perc_fusion
```

## 注意事项

- `robot_control_node` 是唯一直接控制硬件的节点。
- 动作组、云台 PWM、总线舵机都必须共享同一个 `serial_lock`。
- 动作组调用必须通过异步包装函数执行，不能直接在 ROS 2 主循环中调用。
- 动作模仿中的总线舵机写入使用非阻塞锁，拿不到锁就跳过本帧。
- 手臂模仿是实验功能，第一次测试时请架空机器狗或扶稳机身。
