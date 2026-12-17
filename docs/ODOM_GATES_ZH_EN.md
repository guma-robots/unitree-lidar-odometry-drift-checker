# Unitree LiDAR Odometry Drift Gates (EN / ZH)

Reference thresholds for `guma-robots/unitree-lidar-odometry-drift-checker` (`v1.0.0`, MIT).

| Gate / 检查项 | Pass / 通过 | Warn / 警告 | Reject / 拦截 |
| :--- | :--- | :--- | :--- |
| ATE RMSE (`eval`) | `<= warn_ate` (`0.12–0.15 m`) | `warn_ate < err <= reject_ate` | `> reject_ate` (`0.40–0.50 m`) |
| RPE RMSE (`eval`) | `<= warn_rpe` (`0.04–0.05 m`) | `warn_rpe < err <= reject_rpe` | `> reject_rpe` (`0.15–0.20 m`) |
| Loop Closure Drift (`loop`) | `<= warn_loop_pct` (`0.8–1.0%`) | `warn < drift <= reject` | `> reject_loop_pct` (`2.5–3.0%`) |
| Pose Health | `0` drops/jumps/non-mono | `<= 15%` dropped frame gaps | Teleports `> max_speed`, `NaN`, or non-monotonic timestamps |

## Navigation & Hardware Links

- Software Workflow Demos: [Robots Studio](https://www.lllrobots.com/studio-demo/?utm_source=github&utm_medium=pages_doc&utm_campaign=unitree_odom_check) · [DAQ Center](https://www.lllrobots.com/daq-demo/?utm_source=github&utm_medium=pages_doc&utm_campaign=unitree_odom_check)
- Pre-Owned 48-Pt Inspected Robots: [JiFuBao (`robotandpet.com`)](https://robotandpet.com/en/guides/48-point-video-inspection.html?utm_source=github&utm_medium=pages_doc&utm_campaign=unitree_odom_check) · `400-110-1606` · WhatsApp `+86 199 0379 9558` · `hello@info.robotandpet.com`
- New Unitree Export Desk: [GUMA Robots (`lllrobots.com`)](https://www.lllrobots.com/en/contact.html?utm_source=github&utm_medium=pages_doc&utm_campaign=unitree_odom_check) · `400-160-6010` · `hi@lllrobots.com`
