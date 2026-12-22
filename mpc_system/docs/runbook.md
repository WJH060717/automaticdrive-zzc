# 复现与仿真接入

## 目录和运行条件

系统包根目录就是 mpc_system。只打开页面不需要任何依赖。批量实验和平台测试推荐从研究包中的 source/mpc_system 或 Git 仓库中的 mpc_system 运行，父目录含第一版地图生成代码。下列命令使用 Ubuntu 22.04、Python 3.10、Node.js 22 以上，测试环境版本 26.15.1。中间层和网页共用 web/planner.js。环境变量 NODE 可指定 Node 可执行文件绝对路径。当前版本的 Python 进程桥使用 POSIX 管道。

```bash
python -m venv .venv
. .venv/bin/activate
python -m pip install -r requirements.txt
node tests/core.js
python benchmark/geometry.py
node benchmark/run.js runs
python benchmark/check.py runs
node benchmark/margin.js runs/margin
python benchmark/check.py runs/margin
python benchmark/publish.py runs
```

不带私有历史路径时首次得到 2,384 次，追加 1,800 次。最后一步重建分组 CSV 和网页结果文件，若只想复核无需运行此步。研究包中多了 4 份标准路段几何。为得到完整的 2,504 次，第一次调用 run.js 时改用下列命令。

```bash
python benchmark/geometry.py --history ../../fixtures/history --output history.json
node benchmark/run.js runs history.json
```

原版结果可在上级目录以 python simulate.py 和 python verify.py 重新生成，再用 python build_adapter.py /path/to/apollo 生成地图与轨迹样本。上一版的 260 次与本版 4,304 次分别统计。主对照和追加试验总共 1,427,916 步，重复运行不计入样本。

## Apollo 9.0 离线回放

需安装 protoc，例如 Ubuntu 软件包 protobuf-compiler。使用研究包中的协议和内置样本执行以下命令。也可使用 [Apollo v9.0.0 源码根目录](https://github.com/ApolloAuto/apollo/tree/v9.0.0/modules/common_msgs) 替换第一个参数。

```bash
python -m tests.apollo_replay ../../fixtures/apollo9 apollo runs/apollo
```

程序在临时目录编译 protobuf，回读 base_map.bin 和 6 条模拟记录，构造带 10 cm 偏差的定位样本，调用和在线回调相同的 optimize 函数。每条输出 27 点。测试包括急停、时间戳过旧、速度方向冲突、时间非递增、预测不足和非有限位置。apollo 文件夹下输入样本是已执行轨迹的接口夹具，不代表在线规划器输出。地图在局部坐标基础上加 (500000, 3450000) m，是合成投影位置。使用自编程序按 Apollo 地图协议生成，未在 Dreamview 中加载，路由拓扑、地图匹配和在线通行尚待完成。

## 影子节点

在已配置的 Apollo 9.0 仿真环境中确认 CyberRT Python、对应版本的消息绑定及 Node.js 可用，再从 mpc_system 启动以下模块。在线环境应沿用 Apollo 自带协议绑定，不要覆盖它的 protobuf。

```bash
python -m adapters.apollo_node
```

读取 /apollo/localization/pose 和 /apollo/planning，发布到独立通道 /logistics/sim/mpc_trajectory，类型为 ADCTrajectory。该输出仅供记录和旁路对照，不向控制器回写。要求同一时钟、同一地图坐标系、定位后轴参考、固定挡位、规划至少覆盖 2.6 秒。拒绝超出速度包络或定位不同步的输入。缺少角速度或速度过低时，初始前轮转角估计取零。在线影子默认延迟配置为零，需用仿真标定值构建 Engine。只输出重建的轨迹与基本帧信息，未保留完整决策、障碍物语义或底盘状态。丢帧、超时和控制降级须由仿真平台另行验证。

参照 [CyberRT 源码](https://github.com/ApolloAuto/apollo/blob/v9.0.0/cyber/python/cyber_py3/cyber.py)、[定位协议](https://github.com/ApolloAuto/apollo/blob/v9.0.0/modules/common_msgs/localization_msgs/pose.proto)和[官方回放示例](https://github.com/ApolloAuto/apollo/blob/v9.0.0/modules/tools/record_play/rtk_player.py)。速度按车头投影，倒车时 v 为负、输出 s 递减，车头方向不翻转。旧版离线输入 s 随行进递增，本节点重算 s。换挡轨迹需先按挡位切分，不能混用同一消息。

## nuPlan 工具包反馈测试

```bash
python -m pip install -r requirements-nuplan.txt
python -m pip install --no-deps nuplan-devkit==1.1.1
python -m tests.nuplan_loop runs/nuplan
```

[nuPlan 开发工具包](https://github.com/motional/nuplan-devkit)的 AbstractPlanner 接收历史和外部函数提供的 27 个参考点。演示使用 1.05 m 轴距，将 InterpolatedTrajectory 的下一点转向传给工具包 KinematicBicycleModel，再把状态写回历史。正、倒两个方向，三个初始航向，初始 y 为 0.1 m，150 拍，空障碍观测。未使用 mini 日志、完整地图、官方 LQR 或排行榜评分。接入真实场景还需适配参考线、交通灯、车辆参数、障碍预测，并核查[跟踪器的停止分支](https://github.com/motional/nuplan-devkit/blob/master/nuplan/planning/simulation/controller/tracker/lqr.py)对负速度的处理。

## Apollo 路径优化源码对照

使用 g++、CMake、Apollo 9.0 的 [piecewise_jerk 路径子问题](https://github.com/ApolloAuto/apollo/tree/v9.0.0/modules/planning/planning_base/math/piecewise_jerk)及 [OSQP 0.5.0 源码](https://pypi.org/project/osqp/0.5.0/#files)。研究包直接使用以下脚本，所有改动在临时副本完成。

```bash
tar -xzf ../../fixtures/osqp-0.5.0.tar.gz
python benchmark/source_test.py ../../fixtures/path_qp osqp-0.5.0/osqp_sources runs/source
python benchmark/compare_source.py runs/source
```

公开仓库可将首个输入改为 v9.0.0 根目录。编译时仅以断言和标准错误代替日志及调试开关，跳过源码包缺少的 OSQP 示例目标。stock 使用原始路径优化数学代码，taper 给首尾各 6 m 施加渐变的横向二阶导代价。分别对 85 个纵向节点优化后，比较三种轨迹处理方案、三档延迟和五组初态，共 90 次。两份路径的跟踪误差分别相对自身参考线计算。该子问题不包含完整 EM Planner 的决策、速度规划和在线调度。

## 文件口径

- trials.csv 为逐次结果，id 与 steps.csv 关联，pair 表示相同输入。margin 目录的编号独立。suite 为试验组，grid 主网格、extra 附加初态、latency 延迟估计偏差、size 外廓变化、pedestrian 横穿、history 历史路段、repeat 复测、new 新样本。
- steps.csv 的 t 为秒，x、y、s、e 为米，h 为车头弧度，eh 为航向误差角度，steer、cmd 为前轮实际和指令角度，rate 为度每秒，v 和 a 使用带符号 SI 单位，off 是当拍越界标志，gap 为人车净距，ms 是核心计算毫秒数。active 是自由解触限标志。kind 为识别工况，key 为权重组。
- groups.csv 的 n、passed 和 eligible 分别为总数、通过数和振荡可判定数。持续振荡只适用于倒车。失败类别按首要原因编码，off、hit 可另查。没有历史地图边界的重放不计边界判定。
