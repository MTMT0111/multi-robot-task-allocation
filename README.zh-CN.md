# 多机器人任务分配与路线优化

[English](README.md) · [![Replay checks](https://github.com/MTMT0111/multi-robot-task-allocation/actions/workflows/checks.yml/badge.svg)](https://github.com/MTMT0111/multi-robot-task-allocation/actions/workflows/checks.yml) · [100 组明细](docs/sweep.csv)

**三台车同时执行任务，能否一直保持足够的间距？** 九柱地图的 100 组布局中，97 组可以沿原路线同时或错峰出发。剩下三组保留原分工和访问顺序，改道或中途等待，再让三台差速车在同一个 Gazebo 世界里执行。

**[下载离线回放](https://github.com/MTMT0111/multi-robot-task-allocation/raw/main/docs/fleet-player.zip)** · [原始位姿和速度指令](examples/fleet) · [仿真运行记录](https://github.com/MTMT0111/multi-robot-task-allocation/actions/runs/52714777138) · [复现实验](experiments/gazebo)

解压后用浏览器打开 `fleet.html`。选择第 11 组，跳到最近时刻，可以看到第 29.64 秒 R2 与 R3 的车身边缘相距 **9.99 厘米**，要求至少留出 5 厘米。

![三次仿真轨迹、最近车对和实测完工时间](docs/fleet.svg)

| 布局 | 计划完工 | 仿真完工 | 车身之间最小净距 | 车身离墙最小净距 |
| --- | ---: | ---: | ---: | ---: |
| 11 | 66 秒 | 116.60 秒 | 9.99 厘米 | 14.38 厘米 |
| 63 | 56 秒 | 97.58 秒 | 26.56 厘米 | 14.39 厘米 |
| 83 | 78 秒 | 126.18 秒 | 10.45 厘米 | 14.37 厘米 |

三组共 21 次到点停留、9 次返场均通过[回放核验](docs/fleet.csv)。每一步都要等三台车到位，转向、制动、停稳和等待队友都会增加耗时。车身中心相对当前规划线段的最大偏离为 5.60 毫米。每组只运行一次，控制器直接使用 50 Hz 仿真世界位姿。其余 97 组只做了几何检查。

## 多走 2.4 米，能否让团队提前半分钟收工？

九柱地图中，三台车要完成七项任务并返回各自起点。按最近距离派单时，第三台车全程闲置。重新分配任务后，最后一台车的完工时间从 98 秒降至 68 秒，车队总里程从 19.2 米增至 21.6 米。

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

## 三组冲突如何解决

[时空 A*](task_allocation/replan.py) 尝试三台车的六种优先顺序，允许车辆换路或原地等待。每个规划步预留整条线段和两个端点，允许车辆在这一步内以不同进度行驶。规划时要求中心距离至少 40 厘米，比执行要求的 35 厘米多留 5 厘米余量。

![三组改道、等待和到达时间变化](docs/replanned.svg)

第 11 和 63 组只需改道。第 83 组的 R2 还需要分两次等 2 步和 14 步，**任务 D 从第 27 步推迟到第 43 步**。最后返场的仍是 R3，用时 78 步。三组的计划总里程与车队计划完工时间均不变。[逐项对照 21 次到达时间](docs/replanned.csv)

```sh
python -m tools.replan_study --svg replanned.svg --csv replanned.csv
python -m experiments.gazebo.replay
python -m tools.fleet_player --html fleet.html
```

可用 `python -m task_allocation.replan examples/pillars.json --separation .40 --max-ticks 180` 检查自己的场景。这一步支持至多三台车，要求每秒一格、整秒服务、必须返场。按优先级逐车规划可能遗漏可行解，搜索失败不能证明全局无解。

## 求解方法与边界

1. 四邻域广度优先搜索计算可达距离。最近优先法选择当前最近的可行车与任务组合，平局时依次比较服务完成时间和编号。
2. 对每台车的每个可行任务集合，用 Held–Karp 动态规划求最短访问顺序。所有机器人同时出发，每项任务只由具备全部所需能力的一台车完成。
3. 在机器人之间划分任务集合，先最小化最晚完工时间，再在该时间限制内最小化总路程。用整数时间刻度比较方案，避免浮点舍入改变分配结果。

[地图生成器](tools/make_pillars.py)使用 [TurtleBot3 保存的仿真地图](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/tree/5c00d19e09c9844cb2c625e2f83e8e71daf3c611/maps)。每 4×4 个原始像素合为边长 20 厘米的网格，整格距障碍、未知区域和地图边界须超过 15 厘米。共 249 格可走。车辆起点、能力、速度和服务时长为合成设置。

可从 [depot.json](examples/depot.json) 开始修改。`.` 表示通路，`#` 表示障碍，`[x,y]` 从左上角向右、向下递增。`return_to_base` 决定是否返场，`requires` 列出的能力须全部包含在车辆的 `capabilities` 中。上限为 6 台车、12 项任务、4,096 个网格。

分工和错峰阶段没有计算加减速、转向耗时、跟踪误差、电量和共享资源。三车仿真单独测量了执行时间与轨迹偏差，尚未做实车验证。运行 `python -m unittest discover -s tests -v` 可复核分工、路线、错峰、重规划和仿真记录。
