# 多机器人任务分配与路线优化

[English](README.md) · [![Replay checks](https://github.com/MTMT0111/multi-robot-task-allocation/actions/workflows/checks.yml/badge.svg)](https://github.com/MTMT0111/multi-robot-task-allocation/actions/workflows/checks.yml) · [100 组明细](docs/sweep.csv)

三台机器人在一张 TurtleBot3 地图上分担七项任务。先求解分工，再调整冲突路线，最后在 Gazebo 里同时行驶。改成只在冲突路段等待后，三组布局各节省了 **14.10 至 19.58 秒**。两车交会时还剩多少空间？

**[下载四组同步回放](https://github.com/MTMT0111/multi-robot-task-allocation/raw/main/docs/factors.zip)** · [12 次运行明细](docs/factors.csv) · [逐项对照差值](docs/factor-deltas.csv) · [原始记录](examples/factors) · [复现步骤](experiments/gazebo)

## 第 63 组的车身净距为什么又缩小了？

固定任务、路线和放行规则，单独改变两个因素。给控制器收到的位置加上 **4 毫米偏移**，两车最小净距从 **103.805 毫米降到 98.321 毫米**。把放行通知延后 80 至 320 毫秒，R3 多等了 **0.16 秒**，最小净距和车队完工时间都没变。

![第 63 组分别加入通知延迟和位置偏移。无论是否延迟，位置偏移均让最小净距缩小 5.484 毫米，仍高于 50 毫米要求。](docs/factors.svg)

解压后打开 `factors.html`。点击第一组的**最小净距**，在 **58.88 秒**，R2 正从等待放行的 R3 旁边通过。再点 **R3 恢复指令**，无延迟时 R3 在 **61.82 秒**收到移动指令，有延迟时是 **61.98 秒**。这时两车已经错开，四组最后返场的都是 R2。

[12 次 Gazebo 仿真](https://github.com/MTMT0111/multi-robot-task-allocation/actions/runs/53016602563)使用三个仿真种子，每次重新启动。每种条件下三份记录逐字节相同，合计只有**四份不同的轨迹**。偏移和延迟均按固定公式生成。这组结果能说明单一布局下的重复性，无法据此估计真实环境中的波动。

```sh
python -m tools.factors --svg gaps.svg --deltas paired.csv
python -m tools.factor_player compare.html
```

## 只在冲突路段等待，能节省多少时间？

之前的九次仿真选取了三组无法靠错峰出发解决的布局，保持分工、顺序和重规划后的路线一致。把每走一格都等齐三台车改成只在冲突路段等待，三组都提前完工，没有任务比原来更晚开始。代价是两组布局的车身间距缩小。

**[下载九组离线回放](https://github.com/MTMT0111/multi-robot-task-allocation/raw/main/docs/fleet-player.zip)** · [完工与服务时间明细](docs/coordination.csv) · [原始记录](examples/fleet) · [复现步骤](experiments/gazebo)

![三种控制方式的完工时间、最小车身净距与最大轨迹偏差](docs/coordination.svg)

解压后用浏览器打开 `fleet.html`，选 **Seed 63**，依次切换 **Barrier**（逐格同步）、**Local**（只等冲突车辆）与 **Stress**（加入干扰）。点击 **Closest pass** 跳到各组最接近的时刻。加入确认延迟与定位偏移后，车身最小净距降到 9.83 厘米，仍高于本例要求的 5 厘米。

| 布局 | 逐格同步 | 只等冲突车辆 | 节省时间 | 最小车身净距变化 |
| --- | ---: | ---: | ---: | ---: |
| 11 | 116.60 秒 | 97.02 秒 | 19.58 秒 | 9.99 → 24.29 厘米 |
| 63 | 97.58 秒 | 83.48 秒 | 14.10 秒 | 26.56 → 10.38 厘米 |
| 83 | 126.18 秒 | 110.36 秒 | 15.82 秒 | 10.45 → 10.43 厘米 |

[控制器](experiments/gazebo/independent.py)等前车离开冲突路段和端点才放行，其他车辆可以单独推进。三车仍由中央控制器统一接收 50 Hz 同步位姿。[新增六次仿真](https://github.com/MTMT0111/multi-robot-task-allocation/actions/runs/52935004949)与[原三次仿真](https://github.com/MTMT0111/multi-robot-task-allocation/actions/runs/52714777138)每种条件各运行一次，63 次任务停留、27 次返场均通过复核。另 97 组布局只做了几何检查。

```sh
python -m tools.coordination --svg comparison.svg
python -m tools.fleet_player --html fleet.html
```

在仓库根目录使用 Python 3.10 或更高版本，输出文件名须未被占用。若需检查车辆离墙距离，请按[复现说明](experiments/gazebo)检出指定版本的地图。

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
