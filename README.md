<!-- JIFUBAO_TOP_DESK:START -->
> **Overseas New Unitree / Event Rental (EXW-DDP, custom quote · `400-160-6010`)**: [**Wholesale Quote**](https://www.lllrobots.com/en/wholesale-quote.html?utm_source=github&utm_medium=readme_top15&utm_campaign=unitree-lidar-odometry-drift-checker) | [**Event Rental**](https://www.lllrobots.com/en/services/robot-rental.html?utm_source=github&utm_medium=readme_top15&utm_campaign=unitree-lidar-odometry-drift-checker) *(H1-2/H2/H2-X for research & static display only; stage choreography uses G1/R1)*
> **48-Pt Inspected Used Unitree Export (`400-110-1606`)**: [**JiFuBao (`robotandpet.com`)**](https://robotandpet.com/guides/brand-unitree.html?utm_source=github&utm_medium=readme_top15&utm_campaign=unitree-lidar-odometry-drift-checker) — live Shanghai bench-test video & battery health logs
> **Custom Enterprise Dev & Shanghai Tech Tour**: [**B2/Go2 Patrol & Showroom Nav Odometry Dev (IP67; Ex zones require B2-Ex)**](https://www.lllrobots.com/solutions/power-grid-substation-inspection.html?utm_source=github&utm_medium=readme_top15&utm_campaign=unitree-lidar-odometry-drift-checker) | [**Book Shanghai Showroom / Overseas Tech Tour**](https://www.lllrobots.com/en/shanghai-showroom.html?utm_source=github&utm_medium=readme_top15&utm_campaign=unitree-lidar-odometry-drift-checker)
<!-- JIFUBAO_TOP_DESK:END -->

<!-- R49_2026_VISUAL_HERO:START -->
<div align="center">
  <table>
    <tr>
      <td width="50%" align="center"><img src="https://www.lllrobots.com/assets/media/real_20261218_studio_nav_mapping_loop.webp" alt="Unitree 3D LiDAR odometry loop closure 2026"><br><sub><strong>2026 Real Hardware Field Clip</strong> · <a href="https://www.lllrobots.com/studio-demo/?utm_source=github&utm_medium=readme_r49&utm_campaign=unitree-lidar-odometry-drift-checker">Robots Studio Sandbox</a></sub></td>
      <td width="50%" align="center"><img src="https://www.lllrobots.com/assets/media/real_20261218_nav_avoidance_v05.webp" alt="Unitree autonomous navigation SLAM verification 2026"><br><sub><strong>Export, Duty &amp; 48-Pt Used Guides</strong> · <a href="https://robotandpet.com/en/guides/eu-ce-vat-ddp-robot-import.html?utm_source=github&utm_medium=readme_r49&utm_campaign=unitree-lidar-odometry-drift-checker">EU CE/DDP Guide</a> · <a href="https://robotandpet.com/guides/faq.html?utm_source=github&utm_medium=readme_r49&utm_campaign=unitree-lidar-odometry-drift-checker">中文 FAQ</a></sub></td>
    </tr>
  </table>
  <p><strong>30-Second Quickstart:</strong> <code>git clone https://github.com/guma-robots/unitree-lidar-odometry-drift-checker.git &amp;&amp; cd unitree-lidar-odometry-drift-checker &amp;&amp; PYTHONPATH=src python3 -m unittest discover -s tests</code></p>
  <p><a href="https://www.lllrobots.com/daq-demo/?utm_source=github&utm_medium=readme_r49&utm_campaign=unitree-lidar-odometry-drift-checker"><strong>DAQ Center (No Login)</strong></a> · <a href="https://www.lllrobots.com/motion-demo/?utm_source=github&utm_medium=readme_r49&utm_campaign=unitree-lidar-odometry-drift-checker"><strong>Motion Studio Demo</strong></a> · <a href="https://www.lllrobots.com/en/contact.html?utm_source=github&utm_medium=readme_r49&utm_campaign=unitree-lidar-odometry-drift-checker"><strong>GUMA Fleet Quote</strong></a> · <a href="https://robotandpet.com/en/guides/brand-unitree.html?utm_source=github&utm_medium=readme_r49&utm_campaign=unitree-lidar-odometry-drift-checker"><strong>JiFuBao Unitree 48-Pt Guide</strong></a></p>
</div>
<!-- R49_2026_VISUAL_HERO:END -->

# unitree-lidar-odometry-drift-checker

Zero-dependency Python 3.10+ CLI that audits exported Unitree `Go2`, `B2`, and `G1` LiDAR odometry trajectories (`TUM`, `KITTI`, or `CSV`) for `ATE`, `RPE`, dropped pose frames, impossible teleport jumps, and dock-to-dock loop-closure drift.

[中文文档](README_zh.md) · [Bilingual Drift Matrix (GitHub Pages)](https://guma-robots.github.io/unitree-lidar-odometry-drift-checker/) · [Release v1.0.0](https://github.com/guma-robots/unitree-lidar-odometry-drift-checker/releases/tag/v1.0.0)

## What It Catches Before Field Acceptance

When SLAM maps twist or robots miss charging docks, four measurable artifacts show up in the exported pose log:

1. **Absolute Trajectory Drift (`ATE RMSE`)**: compares estimated positions against motion-capture or RTK ground truth (`<= 0.12 m` to `0.15 m` target).
2. **Step-to-Step Relative Slip (`RPE RMSE`)**: exposes local LiDAR scan-matching slip even when start/end look clean.
3. **Pose Teleports & Dropped Frames**: flags sudden pose jumps exceeding robot speed limits (`> 6.0 m/s` Go2, `> 8.0 m/s` B2, `> 4.0 m/s` G1) and `> 1.5x` median dt gaps.
4. **Dock-to-Dock Loop Closure Drift (`loop` mode)**: evaluates closed patrol routes without needing ground-truth capture hardware.

## Quick Start

```bash
# 1. Built-in 8-meter square loop check
PYTHONPATH=src python3 -m unitree_odom_checker.cli demo --profile b2-industrial

# 2. Evaluate TUM pair against ground truth
PYTHONPATH=src python3 -m unitree_odom_checker.cli eval \
  --est examples/b2_patrol_est.tum \
  --gt examples/b2_patrol_gt.tum \
  --profile b2-industrial

# 3. Catch pose teleport spikes & >3% loop drift in CSV
PYTHONPATH=src python3 -m unitree_odom_checker.cli loop \
  --est examples/go2_drift_reject.csv \
  --profile go2-edu \
  --format json
```

## Robot Drift Thresholds

| Profile | Max Speed Guard | ATE RMSE (Warn / Reject) | RPE RMSE (Warn / Reject) | Loop Drift % (Warn / Reject) |
| :--- | :--- | :--- | :--- | :--- |
| `go2-edu` | `6.0 m/s` | `0.15 m` / `0.50 m` | `0.05 m` / `0.20 m` | `1.0%` / `3.0%` |
| `b2-industrial` | `8.0 m/s` | `0.12 m` / `0.40 m` | `0.05 m` / `0.18 m` | `0.8%` / `2.5%` |
| `g1-edu` | `4.0 m/s` | `0.12 m` / `0.40 m` | `0.04 m` / `0.15 m` | `0.8%` / `2.5%` |

## Running Unit Tests

```bash
PYTHONPATH=src python3 -B -m unittest discover -s tests -v
```

All 12 unit tests rely on Python's standard library only (`0` third-party packages). No proprietary SLAM, navigation, `Robots Studio`, `Motion Studio`, or `DAQ Center` internal source code is included.

## Related Open-Source Tools

- ROS 2 DDS network preflight CLI: [guma-robots/unitree-ros2-dds-network-preflight](https://github.com/guma-robots/unitree-ros2-dds-network-preflight)
- Quadruped patrol mission CLI: [guma-robots/unitree-quadruped-inspection-mission](https://github.com/guma-robots/unitree-quadruped-inspection-mission)
- Curated Unitree index: [guma-robots/awesome-unitree-robotics](https://github.com/guma-robots/awesome-unitree-robotics)

## License

MIT — see [LICENSE](LICENSE).
