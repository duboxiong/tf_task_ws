# 提交前自检清单

## 一、目录与编译

- [ ] 仓库根目录就是工作空间根：`src/tf_task/` 直接在根下，没有多一层目录
- [ ] 仓库里**没有** `build/`、`install/`、`log/`
- [ ] `colcon build --symlink-install` 通过，无 warning（代码按 `-Wall -Wextra -Wpedantic` 写的）
- [ ] `ros2 pkg executables tf_task` 列出三个可执行文件
- [ ] `README.md` 顶部填好姓名 / 学号 / 班级

## 二、三道题逐条验收

### 第 1 题 · 静态

- [ ] `ros2 run tf_task static_tf_broadcaster` 起来后日志是 `平移=(0.35, 0.00, 0.18)  旋转=(0.0000, 0.0871, 0.0000, 0.9962)`
- [ ] `ros2 run tf2_ros tf2_echo base_link laser` →
      `Translation: [0.350, 0.000, 0.180]`、`Rotation: in Quaternion [0.000, 0.087, 0.000, 0.996]`
- [ ] 能说清 `q.setRPY(0, 0.1745, 0)` 的三个参数分别是 roll / pitch / yaw，10° 在第二个
- [ ] 能说清为什么用 `StaticTransformBroadcaster`（只发一次、`/tf_static`、晚来的也能收到）
- [ ] 截图：`01_static_echo.png`（上面那条 `tf2_echo` 输出）

### 第 2 题 · 动态

- [ ] `turtlesim_node` + `turtle_teleop_key` + `dynamic_tf_broadcaster` 三个终端都起来了
- [ ] 按方向键时 `ros2 run tf2_ros tf2_echo world turtle1` 的 `Translation` 跟着变
- [ ] 转弯时 `Rotation` 的 z / w 分量跟着变
- [ ] RViz 里 TF 的 `turtle1` 坐标系跟着小乌龟移动（Fixed Frame = world）
- [ ] 能说清"为什么每帧都要刷新时间戳"、"为什么只有 yaw"
- [ ] 截图：`02_dynamic_echo.png`（两个不同时刻的 `tf2_echo`，数值不同）、`03_rviz_tf.png`

### 第 3 题 · 监听器

- [ ] 先起第 1 题的广播器，再 `ros2 run tf_task tf_listener`，每 1 s 打一行
- [ ] 输出是 `平移: 0.35 0.00 0.18 | 旋转(xyzw): 0.00 0.09 0.00 1.00`
- [ ] **能当场指出 `lookupTransform` 第一个参数是 target（参考系），第二个是 source（被表达的系）**
- [ ] 能说出参数写反后得到什么（平移约 `-0.31, 0.00, -0.24`，四元数 y 反号）—— 这是作业要求"分清 source / target"的考点
- [ ] 截图：`04_listener.png`

## 三、答辩时可能被追问的三件事

| 问题 | 一句话回答 |
|---|---|
| 为什么第 1 题发一次就够，第 2 题要每帧发？ | 静态边是安装尺寸，`/tf_static` 用 `transient_local`，一条消息能一直给后来的订阅者；动态边是小乌龟的实时位姿，每帧都在变，且带时间戳，`/tf` 用 `volatile` |
| 10° 为什么写成 0.1745，写在哪个参数？ | 弧度 = 10 × π / 180 ≈ 0.174533；`setRPY(roll, pitch, yaw)` 的第二个参数是 pitch，所以 `q.setRPY(0, 0.1745, 0)` |
| `tf2` 和 `tf2_ros` 什么关系？ | `tf2` 管数学（四元数、变换矩阵），`tf2_ros` 管通信（广播器、Buffer、Listener），两个都要依赖 |

## 四、发给老师的消息模板

> 老师好，TF 树作业已完成，仓库：`https://github.com/<你的用户名>/<仓库名>`
>
> - 三个节点在同一个功能包 `tf_task` 里：`static_tf_broadcaster`（base_link → laser，前 0.35 / 高 0.18 / 俯仰 10°）、`dynamic_tf_broadcaster`（订阅 /turtle1/pose，发 world → turtle1）、`tf_listener`（每 1 s 查 base_link ← laser）
> - `colcon build` 通过；`tf2_echo base_link laser` 得到 translation 0.35 0.00 0.18、rotation 0.00 0.09 0.00 1.00
> - 第 3 题的 source/target 方向：`lookupTransform("base_link", "laser", now())`，第一个参数是参考系 target，写反会得到 -0.31 0.00 -0.24
> - 运行截图在 `screenshots/`，复现步骤在 `README.md`
