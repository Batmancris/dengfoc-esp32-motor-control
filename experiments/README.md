# 六轴调参实验

[返回项目首页](../README.md) · [参数汇总](data/six_motor_selected_parameters.csv) · [采样原始文件](raw/) · [汇总数据](data/) · [全部图表](figures/png/)

## 板卡与轴号

| 代号 | 图中标记 | 驱动板及电机 | 位置实验单向行程 |
| --- | --- | --- | --- |
| M06-A | M2006 A1、A2 | 双路 A，axis0、axis1 | 5 圈 |
| M06-B | M2006 B1、B2 | 双路 B，axis0、axis1 | 5 圈 |
| M08-S | M3508 A0 | 单路，axis0 | 1 圈 |
| M08-D | M3508 B1 | 双路，axis1 | 1 圈 |

`board_id` 是公开数据使用的板卡代号。参数表反映实验记录中的候选值和当时的验证情况。M2006 另有保存后回读记录，断电重启后的持久性仍需单独确认。设备当前配置应从驱动器读取。

## 如何读图

| 试验 | 跟踪误差 | 实测峰值电流 |
| --- | --- | --- |
| 速度 P 扫描 | [误差](figures/png/velocity_kp_sweep.png) | [电流](figures/png/velocity_kp_peak_current.png) |
| 速度 I 扫描 | [误差](figures/png/velocity_ki_sweep.png) | [电流](figures/png/velocity_ki_peak_current.png) |
| 位置 P 扫描 | [误差](figures/png/position_gain_sweep.png) | [电流](figures/png/position_gain_peak_current.png) |
| 速度 PI 验证 | [误差](figures/png/final_velocity_validation.png) | [电流](figures/png/final_velocity_peak_current.png) |

- 速度统计先计算每段保持期间的平均绝对跟踪误差，再比较独立试验。误差棒表示试验间的一个样本标准差，只有一次试验时无法估计重复性。
- 位置误差是运动过程的跟踪指标。评价最终到位精度时需另外查看行程结束时的样本。黑色叉号标记中止记录。
- [电流跟踪表](data/velocity_iq_tracking_time_series.csv) 包含 5,554 个采样点。六张电流图按 100 ms 分组展示目标和实测 Iq。评估实际输出转矩还需标定。

![单路 M3508 的电流跟踪](figures/png/current_tracking_m3508_a0.png)

## 离线复现

在仓库根目录使用 Python 3.9 和独立虚拟环境运行以下命令。脚本只读取 69 个原始 CSV 中的相关试验，重新生成 10 张数据表及 14 组 PNG 和 SVG 图。Git 只跟踪 PNG 版本。无需连接驱动器。

```sh
python -m pip install -r experiments/requirements.txt
python experiments/plot_six_motor_tuning.py
```
