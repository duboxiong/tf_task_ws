# ROS 2 TF 树作业（静态 / 动态 / 监听）

一个工作空间一个功能包 `tf_task`，里面三个可执行文件，正好对应作业的三道题：

| 题号 | 可执行文件 | 发/查的边 | 用的类 | 话题 |
|---|---|---|---|---|
| 1 静态 | `static_tf_broadcaster` | `base_link` → `laser` | `tf2_ros::StaticTransformBroadcaster` | `/tf_static` |
| 2 动态 | `dynamic_tf_broadcaster` | `world` → `turtle1` | `tf2_ros::TransformBroadcaster` | `/tf` |
| 3 监听 | `tf_listener` | 查 `base_link` ← `laser` | `tf2_ros::Buffer` + `TransformListener` | 订阅 `/tf`、`/tf_static` |

```
tf_task_ws/
├── src/tf_task/
│   ├── CMakeLists.txt
│   ├── package.xml
│   ├── include/tf_task/                  # 只放声明，给外部复用
│   │   ├── static_tf_broadcaster.hpp
│   │   ├── dynamic_tf_broadcaster.hpp
│   │   └── tf_listener.hpp
│   ├── src/                              # 实现 + 三个只有 main() 的入口
│   │   ├── static_tf_broadcaster.cpp          # 类实现（编进 libtf_task_nodes.so）
│   │   ├── static_tf_broadcaster_main.cpp     # 只有 int main()
│   │   ├── dynamic_tf_broadcaster.cpp
│   │   ├── dynamic_tf_broadcaster_main.cpp
│   │   ├── tf_listener.cpp
│   │   └── tf_listener_main.cpp
│   └── launch/
│       ├── static_demo.launch.py        # 第 1 题 + 第 3 题，一条命令跑完
│       └── turtle_demo.launch.py        # 第 2 题：turtlesim + 动态广播器
├── screenshots/                         # 三张运行截图 + 说明
└── README.md
```

---

## 0. 编译

Ubuntu 22.04 + ROS 2 Humble（20.04 + Foxy 同样能编，代码只用了两版共有的 API；WSL2 里也能直接跑）：

```bash
git clone <仓库地址> ~/tf_task_ws      # 仓库根目录就是工作空间根，src/ 直接在下面
cd ~/tf_task_ws
rosdep install --from-paths src --ignore-src -y   # 跳过也行，desktop 版依赖已齐
colcon build --symlink-install
source install/setup.bash
```

检查三个可执行文件都在：

```bash
ros2 pkg executables tf_task
# static_tf_broadcaster
# dynamic_tf_broadcaster
# tf_listener
```

---

## 0.1 为什么拆成「头文件 / 实现 / main」

| 文件 | 职责 | 谁会用 |
|---|---|---|
| `include/tf_task/*.hpp` | 类的声明 + 参数说明 | 别的包、单元测试 |
| `src/*.cpp` | 实现（不含 `main`），编成 `libtf_task_nodes.so` | 本包的可执行文件、外部项目 |
| `src/*_main.cpp` | 只有 `int main()` | 生成 `ros2 run` 的三个可执行文件 |

这样拆的三个好处：

1. **能复用**：复杂项目里经常要在同一个进程里跑多个节点，或者把某个节点当工具类调，
   `#include "tf_task/tf_listener.hpp"` 就能拿到 `tf_task::TfListener`，不用抄源码；
2. **能测**：`TfListener::try_lookup()`、`StaticTfBroadcaster::transform()`、
   `DynamicTfBroadcaster::publish_pose()` 都是公开方法，不启进程也能验证；
3. **能组合**：三个类的构造函数签名都是 `explicit X(const rclcpp::NodeOptions &)`，
   满足 `rclcpp_components` 的要求，想改成组合节点只差两行注册。

### 在别的包里复用

```cmake
find_package(tf_task REQUIRED)
target_link_libraries(my_node PRIVATE tf_task::tf_task_nodes)
```

```cpp
#include "tf_task/tf_listener.hpp"

auto listener = std::make_shared<tf_task::TfListener>();
// 也可以只借它的查询能力，自己决定什么时候查、查到之后干什么
geometry_msgs::msg::TransformStamped tf;
if (listener->try_lookup(tf)) {
  // ...
}
```

> 想把三个节点做成**组合节点**（多个节点同进程、可零拷贝）：在 `CMakeLists.txt` 里
> `find_package(rclcpp_components REQUIRED)`、
> `rclcpp_components_register_nodes(tf_task_nodes "tf_task::TfListener")`，
> 并在对应的源文件末尾加 `RCLCPP_COMPONENTS_REGISTER_NODE(tf_task::TfListener)` 即可。
> 类的构造函数已经按这个要求写了，不用改。

### 参数一览（`--ros-args -p 名字:=值` 覆盖）

| 节点 | 参数 | 默认值 |
|---|---|---|
| `static_tf_broadcaster` | `x` / `y` / `z` | 0.35 / 0.0 / 0.18 |
|  | `roll` / `pitch` / `yaw`（弧度） | 0.0 / 0.174533 / 0.0 |
|  | `parent_frame` / `child_frame` | base_link / laser |
| `dynamic_tf_broadcaster` | `parent_frame` / `child_frame` | world / turtle1 |
|  | `pose_topic` | /turtle1/pose |
| `tf_listener` | `target_frame` / `source_frame` | base_link / laser |
|  | `print_period_ms` | 1000 |

---

## 1. 第 1 题 · 静态 TF：`base_link` → `laser`

**题目**：雷达装在相对中心前 0.35 m、高 0.18 m、向下倾斜 10° 的位置，发一条 `base_link -> laser` 的边。

```bash
ros2 run tf_task static_tf_broadcaster
```

预期日志：

```
[INFO] [static_tf_broadcaster]: 静态 TF base_link -> laser  平移=(0.35, 0.00, 0.18)  旋转=(0.0000, 0.0871, 0.0000, 0.9962)
```

另开一个终端验证：

```bash
ros2 run tf2_ros tf2_echo base_link laser
```

```
At time 1764xxxxxx.xxxxxx
- Translation: [0.350, 0.000, 0.180]
- Rotation: in Quaternion [0.000, 0.087, 0.000, 0.996]
```

和作业里"应该看到"的 `translation 0.35 0.00 0.18`、`rotation 约 0.00 0.09 0.00 1.00` 一致。
用 launch 文件起（顺带把第 3 题的监听器一起起来）：

```bash
ros2 launch tf_task static_demo.launch.py
ros2 launch tf_task static_demo.launch.py tilt_deg:=0.0      # 不倾斜，rotation 变成 0 0 0 1
```

**四个要点**

1. **平移取 x=0.35 / y=0 / z=0.18**。REP-103 约定 `base_link` 的 x 朝前、y 朝左、z 朝上，所以"前 0.35 m、高 0.18 m"就是 `(0.35, 0, 0.18)`。
2. **10° 要换成弧度**：`10 × π / 180 = 0.174533`。作业注释里写的 `0.1745` 是它的四位小数近似。
3. **俯仰放在 `setRPY` 的第二个参数上**：`q.setRPY(roll, pitch, yaw)`，所以是 `q.setRPY(0, 0.1745, 0)`。写成 `setRPY(0, 0, 0.1745)` 就变成绕 z 转（航向偏 10°），数值会完全不同。正号使 laser 的 z 轴向前倾、扫描平面下压 10°，正好是"向下倾斜"。
4. **四元数算出来是 `(0, 0.0872, 0, 0.9962)`**：y = sin(10°/2) = sin 5° = 0.0872，w = cos 5° = 0.9962，所以 `tf2_echo` 两位小数显示 `0.00 0.09 0.00 1.00`。

为什么用 `StaticTransformBroadcaster`：安装尺寸不会变，它发到 `/tf_static`（QoS 是 `transient_local`），**只发一次**，晚启动的 `tf2_echo` / RViz / 监听节点都能补收到，也不会像 `/tf` 那样 10 s 后过期。

---

## 2. 第 2 题 · 动态 TF：`world` → `turtle1`

**题目**：跑 `turtlesim_node` 和 `turtle_teleop_key`，订阅 `/turtle1/pose`，把小乌龟位姿实时发成 `world -> turtle1` 的动态边。

```bash
# 终端 1：窗口
ros2 run turtlesim turtlesim_node
# 终端 2：方向键控制（这个终端要独占，所以没放进 launch）
ros2 run turtlesim turtle_teleop_key
# 终端 3：动态广播器
ros2 run tf_task dynamic_tf_broadcaster
```

或者一次起前两个：

```bash
ros2 launch tf_task turtle_demo.launch.py
ros2 run turtlesim turtle_teleop_key     # 另开终端
```

预期日志（被 `RCLCPP_INFO_THROTTLE` 限成 1 s 一条，否则几十赫兹会把终端刷爆）：

```
[INFO] [dynamic_tf_broadcaster]: 已订阅 /turtle1/pose，把位姿转发成动态 TF：world -> turtle1
[INFO] [dynamic_tf_broadcaster]: 动态 TF world -> turtle1 : x=5.54 y=5.55 theta=0.00 rad
[INFO] [dynamic_tf_broadcaster]: 动态 TF world -> turtle1 : x=6.12 y=5.55 theta=0.00 rad
```

验证 —— 数值跟着小乌龟动：

```bash
ros2 run tf2_ros tf2_echo world turtle1
```

```
- Translation: [6.120, 5.544, 0.000]      # 按方向键 ← → ↑ ↓ 时会变
- Rotation: in Quaternion [0.000, 0.000, 0.479, 0.878]   # theta 变化 -> z/w 变化
```

RViz 里看坐标系跟着动：

```bash
rviz2
# Fixed Frame 填 world
# Add -> By display type -> TF -> 勾上 Show Names / Show Axes
```

**四个要点**

1. **每帧都要新时间戳**。`t.header.stamp = this->now()` 写在回调里，不能只发一次；否则 tf2 缓存里只有一个时刻的边，查询当前时刻会报外推失败。
2. **只有 yaw**。小乌龟是平面运动，`Pose` 里只有朝向角 `theta`，所以 `q.setRPY(0, 0, theta)`，z 恒为 0。
3. **`Pose` 没有 header**，它的时间戳只能自己取 `this->now()`。
4. **`/tf` 与 `/tf_static` 的区别**：动态边发 `/tf`（`volatile`，丢了就丢了，下一帧再来）；静态边发 `/tf_static`（`transient_local`，留着给后来的订阅者）。

---

## 3. 第 3 题 · 监听器：查 `base_link` ← `laser`

**题目**：每 1 s 打印一次 `base_link` 到 `laser` 的平移和旋转（先启动第 1 题的节点）。

```bash
# 终端 1
ros2 run tf_task static_tf_broadcaster
# 终端 2
ros2 run tf_task tf_listener
```

预期输出：

```
[INFO] [tf_listener]: 监听 base_link <- laser，每 1 s 打印一次
[INFO] [tf_listener]: base_link <- laser | 平移: 0.35 0.00 0.18 | 旋转(xyzw): 0.00 0.09 0.00 1.00
[INFO] [tf_listener]: base_link <- laser | 平移: 0.35 0.00 0.18 | 旋转(xyzw): 0.00 0.09 0.00 1.00
```

先启动监听器、后启动广播器时，前一秒会看到：

```
[WARN] [tf_listener]: 查询失败：Invalid frame ID "base_link" passed to lookupTransform argument target_frame - frame does not exist
```

边一发出来就恢复正常 —— 这是 `try/catch` 在起作用，不是崩溃。

### ★ 谁是 source，谁是 target（作业专门强调的一点）

`tf2` 的接口是

```cpp
buffer_->lookupTransform(target_frame, source_frame, time)
```

| 参数 | 位置 | 含义 | 本题取值 |
|---|---|---|---|
| `target_frame` | 第 1 个 | **参考系**，结果表示在它里面 | `base_link` |
| `source_frame` | 第 2 个 | **被表达的系**，即"谁的位置" | `laser` |

所以要写 `lookupTransform("base_link", "laser", now())`，读作"laser 在 base_link 下在哪"，得到 `(0.35, 0.00, 0.18)`。

**写反了不会报错，但数值全错**：`lookupTransform("laser", "base_link")` 拿到的是这条边的逆，
平移约 `(-0.31, 0.00, -0.24)`、四元数 y 分量反号（`0.00 -0.09 0.00 1.00`）。正因为不报错，才要自己分清。

命令行同理：`ros2 run tf2_ros tf2_echo base_link laser` 的**第一个参数是参考系**（target），第二个是待查的系（source），所以它打印的是 `laser` 在 `base_link` 下的位姿。

> 小提示：`tf2_ros` 自己那些 `tf2_echo` 源码里的变量名把第一个参数叫 `source_frame`，和 `lookupTransform` 的命名正好相反，看源码时容易被绕进去。以 `lookupTransform(target, source)` 的定义为准。

---

## 4. 常见坑

| 现象 | 原因 | 处理 |
|---|---|---|
| `tf2_echo` 打出 `Invalid frame ID "laser" passed to canTransform` | 广播器没启动 / 帧名拼错 | 先 `ros2 run tf_task static_tf_broadcaster`，再 `ros2 topic echo /tf_static --once` 看有没有数据 |
| `Lookup would require extrapolation into the future` | 动态边的时间戳用了旧的，或 `lookupTransform` 传了未来时刻 | 每帧刷新 `t.header.stamp`；查询用 `this->now()` 或 `tf2::TimePointZero` |
| `tf2_echo base_link laser` 打出 `-0.31 -0.00 -0.24` | source/target 反了 | 第一个参数写参考系 `base_link` |
| 旋转打出来是 `0 0 0.09 1` 而不是 `0 0.09 0 1` | `setRPY` 三个参数位置写错（把 pitch 写到 yaw 上） | `setRPY(roll, pitch, yaw)`，俯仰在中间 |
| 编译报 `turtlesim/msg/pose.hpp: No such file` | `package.xml` / `CMakeLists.txt` 少了 `turtlesim` | `<depend>turtlesim</depend>` + `ament_target_dependencies(... turtlesim)` |
| `colcon build` 报 `expected [double] got [string]` | launch 参数当字符串传给了 double 参数 | 本仓库用 `PythonExpression` 把 `tilt_deg` 换算成浮点弧度，已规避 |
| RViz 里 TF 不显示 | Fixed Frame 空着，或没装 TF 插件 | Fixed Frame 填 `world`（第 2 题）/ `base_link`（第 1 题），Add → TF |

---

## 5. 交付说明

代码按 Humble / Foxy 共有的真实 API 写，包含两处容易被写错、也最容易在答辩时被问到的细节：

- 第 3 题的 `lookupTransform(target, source)` 参数顺序（见 §3，附写反后的错误数值对照）；
- 第 2 题动态边必须每帧刷新时间戳，而第 1 题静态边只发一次。

提交前三张运行截图已经放在 `screenshots/` 里（静态 `tf2_echo`、按方向键前后的动态 `tf2_echo`、监听器每 1 s 的输出），说明见 [screenshots/README.md](screenshots/README.md)。
