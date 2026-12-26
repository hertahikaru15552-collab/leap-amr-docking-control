# P0-17d · 单工位精调节点

车端运行于 RK3566。此目录保留控制器、配置、离线测试及构建定义。示例仅覆盖编译与测试，不会启动运动节点。

| 源文件 | 职责 |
| --- | --- |
| [core.hpp](src/core.hpp) | 几何拟合、工位误差、速度控制律、限幅和斜坡 |
| [config.hpp](src/config.hpp) 与 [p0.yaml](config/p0.yaml) | 参数解析、几何目标、速度约束与超时 |
| [guard.hpp](src/guard.hpp) | 独立发送线程、更新租约和退出归零 |
| [permit.hpp](src/permit.hpp) | MotionPermit 服务请求和状态确认 |
| [node.cpp](src/node.cpp) | 传感器检查、状态切换、对齐与停稳复核 |

## 离线审查

在已加载 ROS 2 Humble 环境的 Ubuntu 22.04 中，从仓库根目录执行。需要 colcon、ament、rosidl、rclcpp、geometry_msgs、sensor_msgs、nav_msgs 和 tf2_msgs。使用干净工作区，避免同名接口包覆盖。

```bash
colcon build --base-paths firmware_watchdog/leap_interfaces ros2_p0_controller \
  --cmake-args -DP0_REVIEW=ON
source install/setup.bash
ctest --test-dir build/leap_p0 --output-on-failure
```

测试涵盖参数约束、发布租约超期、发送失败、归零失败、方向、速度、覆盖、平面拟合、数据丢失与时钟。接口包不使用 P0_REVIEW，构建时可能提示该选项未使用。

## 工程边界

- 17d 确认 Enabled 后停止周期性 STATUS 查询，运行段依赖本地保护和下位机失联锁止。尾部零速发送完毕后静默 70 ms，执行 STOP 并确认 Manual。
- YAML 保留实验时的工位几何和覆盖假设，包括允许受限后退的配置。实际部署依赖安装标定、环境净空、独立急停和现场监护。配置不可直接视为其他底盘的安全参数。
- 公开副本通过 C 标准库的 P_tmpdir 定位进程互斥锁，保留 Linux 上的单例保护。现场脚本和私有记录均未收录。
