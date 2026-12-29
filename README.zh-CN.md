# 多机器人任务分配与路线优化

[English](README.md) · [![Replay checks](https://github.com/MTMT0111/multi-robot-task-allocation/actions/workflows/checks.yml/badge.svg)](https://github.com/MTMT0111/multi-robot-task-allocation/actions/workflows/checks.yml) · [100 组明细](docs/sweep.csv)

**多走 2.4 米，能否让团队提前半分钟收工？** 九柱地图中，三台车要完成七项任务并返回各自起点。按最近距离派单时，第三台车全程闲置。重新分配任务后，最后一台车的完工时间从 98 秒降至 68 秒，车队总里程从 19.2 米增至 21.6 米。

![九柱地图上的最优路线与两种方法的时间对比](docs/pillars.svg)

## 复现

建议使用 Python 3.10 及以上版本的虚拟环境。程序只依赖标准库。

```sh
git clone https://github.com/MTMT0111/multi-robot-task-allocation.git
cd multi-robot-task-allocation
python -m pip install .
multi-robot-task-allocation examples/pillars.json --svg routes.svg
multi-robot-task-allocation examples/depot.json --svg depot.svg
python -m tools.sweep
```

求解器输出 JSON，包含每台车的任务顺序、到达和服务时间、完整网格路径。`--svg` 可省略，重跑需要换文件名。最后一条命令输出 100 组 CSV 记录及汇总。

## 这次为什么更快

最近优先法给 R1 分了四项任务，R2 三项。精确解让 R3 接手 E、G 两项巡检，R2 完成 C、D，R1 完成 A、B、F。三台车分别用时 68、64、46 秒。另一个[仓库货架示例](docs/depot.svg)无需返回，最晚完工时间从 21 秒降到 17 秒。

[批量实验](tools/sweep.py)固定这张地图、车辆、速度、能力和服务时长，用 0 到 99 的随机种子重新放置七项任务，避开起点和重复位置。100 组中 93 组更快，7 组持平，全部样例节省时间的中位数为 16 秒。81 组的总里程增加。结果来自同一张图上的合成调度场景。

## 三台车同时出发会不会相撞？

100 组位置中，36 组允许同时出发。固定任务和路径，允许每台车延迟 0 到 12 秒、按整秒选择后，又有 43 组满足间距。第 3 号布局中，两台车原本在第 18 秒中心重合。让 R1 晚 9 秒出发后，最近中心距离为 42.4 厘米，最后一台车只晚 3 秒完工。

![第 3 号布局的路线与连续距离](docs/traffic.svg)

车辆按半径 15 厘米的圆盘计算，另留 5 厘米间隙，中心距离至少为 35 厘米。出发前占用起点，服务时原地等待，到达后持续占用终点。检查器按每段相对速度解析计算最近距离，能发现两次采样之间的冲突。先最小化团队完工时间，再最小化各车等待之和。

```sh
python -m task_allocation.traffic examples/pillars.json --radius .15 --margin .05
python -m tools.traffic_study --csv traffic.csv --svg traffic.svg
python -m tools.extended_delays --csv extended.csv
```

第一条命令检查原始展示布局，其最近距离为 1.20 米。后两条分别复算[100 组调度](docs/traffic.csv)和[未解决的 21 组](docs/extended.csv)。将延迟上限放宽到 60 秒后，又有 18 组满足间距，完工时间增量中位数为 13 秒。上限再放宽到 120 秒没有新解。

第 11、63、83 号布局必须改变路径、分工或引入中途等待。对固定路线每隔 0.5 秒检查一次相对出发时差，任意时差到最近检测点最多 0.25 秒，按 0.2 米/秒折算最多偏离 5 厘米。即便加上这部分，三组中受限车对能达到的最小间距上界也只有 5、25、33.3 厘米。[计算与检验](tools/extended_delays.py)

## 求解方法与边界

1. 四邻域广度优先搜索计算可达距离。最近优先法选择当前最近的可行车与任务组合，平局时依次比较服务完成时间和编号。
2. 对每台车的每个可行任务集合，用 Held–Karp 动态规划求最短访问顺序。所有机器人同时出发，每项任务只由具备全部所需能力的一台车完成。
3. 在机器人之间划分任务集合，先最小化最晚完工时间，再在该时间限制内最小化总路程。用整数时间刻度比较方案，避免浮点舍入改变分配结果。

[地图生成器](tools/make_pillars.py)使用 [TurtleBot3 保存的仿真地图](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/tree/5c00d19e09c9844cb2c625e2f83e8e71daf3c611/maps)。每 4×4 个原始像素合为边长 20 厘米的网格，整格距障碍、未知区域和地图边界须超过 15 厘米。共 249 格可走。车辆起点、能力、速度和服务时长为合成设置。

可从 [depot.json](examples/depot.json) 开始修改。`.` 表示通路，`#` 表示障碍，`[x,y]` 从左上角向右、向下递增。`return_to_base` 决定是否返场，`requires` 列出的能力须全部包含在车辆的 `capabilities` 中。上限为 6 台车、12 项任务、4,096 个网格。

分工求解器先按独立路线计算，再用间距工具检查错峰出发。模型未处理加减速、转向耗时、跟踪误差、电量和共享资源，尚未通过多车实跑验证。运行 `python -m unittest discover -s tests -v` 可复核分工、路线和错峰实验。
