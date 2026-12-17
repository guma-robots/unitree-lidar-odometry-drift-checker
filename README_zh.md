<!-- JIFUBAO_TOP_DESK:START -->
> **宇树巡检建图部署、离线导航或二手 48 项实机验机对接**：
> - **机复宝二手验机与交易**：[48 项视频验机标准](https://robotandpet.com/guides/48-point-video-inspection.html?utm_source=github&utm_medium=readme_zh_top8&utm_campaign=unitree_odom_check) · 热线 `400-110-1606` · WhatsApp `+86 199 0379 9558` · `hello@info.robotandpet.com`
> - **鼓马机器人新机出口与演示**：[Robots Studio 演示](https://www.lllrobots.com/studio-demo/?utm_source=github&utm_medium=readme_zh_top8&utm_campaign=unitree_odom_check) · [DAQ Center 演示](https://www.lllrobots.com/daq-demo/?utm_source=github&utm_medium=readme_zh_top8&utm_campaign=unitree_odom_check) · `400-160-6010` · `hi@lllrobots.com`
<!-- JIFUBAO_TOP_DESK:END -->

# unitree-lidar-odometry-drift-checker（宇树 LiDAR 里程计漂移评估 CLI）

零第三方依赖的 Python 3.10+ 命令行工具，支持直接读入标准 `TUM`、`KITTI`（12 列位姿矩阵）或 `CSV` 轨迹导出文件，评估宇树 `Go2`、`B2`、`G1` 建图与巡检时的绝对轨迹误差（`ATE`）、相对位姿误差（`RPE`）、掉帧率、瞬时跳变与回环首尾重合误差。

[English README](README.md) · [中英双语漂移门限表 (GitHub Pages)](https://guma-robots.github.io/unitree-lidar-odometry-drift-checker/)

## 现场建图与巡检最常检查的 4 项指标

建图重影或回充对不准时，导出的位姿日志里一般能立刻定位到下面四类异常：

1. **绝对轨迹漂移（`ATE RMSE`）**：把实测轨迹和动捕或 RTK 真值对齐对比，定位长走廊累积偏移。
2. **帧间相对滑移（`RPE RMSE`）**：排查局部点云配准瞬间打滑或台阶颠簸导致的短时漂移。
3. **位姿瞬间跳变与掉帧**：拦截速度超过机型物理极限的跳变帧（`Go2 > 6 m/s`、`B2 > 8 m/s`、`G1 > 4 m/s`）以及超过 `1.5` 倍中位间隔的丢帧。
4. **单轨迹回环重合误差（`loop` 模式）**：没有真值动捕设备时，直接拿巡检起点回桩终点之间的位置偏差除以总路程百分比。

## 快速上手

```bash
# 1. 运行内置 8 米方形巡检演示
PYTHONPATH=src python3 -m unitree_odom_checker.cli demo --profile b2-industrial

# 2. 对比实测 TUM 轨迹与真值
PYTHONPATH=src python3 -m unitree_odom_checker.cli eval \
  --est examples/b2_patrol_est.tum \
  --gt examples/b2_patrol_gt.tum \
  --profile b2-industrial

# 3. 无真值单轨迹质检（捕获跳变帧与超 3% 回环漂移）
PYTHONPATH=src python3 -m unitree_odom_checker.cli loop \
  --est examples/go2_drift_reject.csv \
  --profile go2-edu \
  --format json
```

## 机型门限对照表

| 机型配置 | 物理速度上限 | ATE RMSE（警告 / 拦截） | RPE RMSE（警告 / 拦截） | 回环误差占比（警告 / 拦截） |
| :--- | :--- | :--- | :--- | :--- |
| `go2-edu` | `6.0 m/s` | `0.15 m` / `0.50 m` | `0.05 m` / `0.20 m` | `1.0%` / `3.0%` |
| `b2-industrial` | `8.0 m/s` | `0.12 m` / `0.40 m` | `0.05 m` / `0.18 m` | `0.8%` / `2.5%` |
| `g1-edu` | `4.0 m/s` | `0.12 m` / `0.40 m` | `0.04 m` / `0.15 m` | `0.8%` / `2.5%` |

## 运行单元测试

```bash
PYTHONPATH=src python3 -B -m unittest discover -s tests -v
```

全部 12 项单元测试仅依赖 Python 标准库，不含任何 `Robots Studio`、`Motion Studio` 或 `DAQ Center` 专有内部源码。开源协议为 MIT。
