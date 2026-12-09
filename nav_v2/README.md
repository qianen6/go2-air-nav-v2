# Go2 Air V2：无界面、只读真机导航 Demo

采集端仅开启/关闭雷达数据流，不发送运动指令。回放无需联网。不改动原 Lab1/Lab2 或 shadow_nav.py。

## 采集与回放（PowerShell）

在仓库根目录运行；先将 $robotIp 和 $robotSn 设为你自己的设备 IP 和序列号：

    .\.go2-venv\Scripts\python.exe -m nav_v2.sensors recordings/empty --ip $robotIp --sn $robotSn --seconds 30
    .\.go2-venv\Scripts\python.exe -m nav_v2.replay recordings/empty
    .\.go2-venv\Scripts\python.exe -m unittest discover -s nav_v2/tests -v

采集时在本地终端输入宇树邮箱和密码；每次使用不同的输出目录。空场之后，保持同一初始朝向，分别在左前方、右前方放置同一个纸箱，记录纸箱相对于机身参考点的实测距离和方向，分别采集到 recordings/box-left 与 recordings/box-right。

每个目录含完整的解码 XYZ 数组、事件索引和采集清单，不写入认证信息。满负荷 30 秒粗估数十至两百 MB，以实际点数和 dtype 为准。manifest 的 complete 表示采集正常收尾，不替代数据验收。回放报告中的 cloud:READY 表示有有效点云和足够新的位姿，不代表地图可通行。

## 当前验收

- 已通过 6 项合成测试：完整点云往返、回放确定性、左右轴变换、位姿陈旧、无效位姿与点云、无点云等待。
- 同步采用最新已接收位姿，接受最大 0.2 秒接收时间差，不宣称硬件时间同步。采集每 50 ms 记录一次看门狗状态；点云超过 0.5 秒未更新进入 WAIT_CLOUD。
- 保留设备源时间与体素元数据。起点取首个有效配对位姿，不使用课程固定 0.27 m 偏移。传感器与机身的外参、地面高度、回波过滤均待真机标定。
- 新录制和导航预览尚未做真机采集验收。


## 完整 Demo 的测试顺序

1. 离线仿真：在项目根目录运行：

       .\.go2-venv\Scripts\python.exe -m nav_v2.sim all

   仿真使用 10 cm 栅格、近似圆形机身和理想运动学；真机预览用 5 cm 栅格。结果见 outputs/simulation.jsonl。测试记录是固定布局单次运行，不是现场通过率。

2. 按上文录制三组场景。使用录制结果校准 odom 坐标系中的地面高度、坐标方向和实际雷达覆盖。不要把未观测区域当自由区。
3. 将下列命令里的 0.0 改为实测地面高度（单位米）。先离线回放导航，再运行真机只读预览：

       .\.go2-venv\Scripts\python.exe -m nav_v2.replay_nav recordings/empty --floor-z 0.0 --goal 5 0
       .\.go2-venv\Scripts\python.exe -m nav_v2.run_shadow recordings/preview --ip $robotIp --sn $robotSn --floor-z 0.0 --goal 5 0 --seconds 30

   真机入口打印路径、临时航点及 vx/wz 建议值，不下发速度。WAIT_MAP 表示当前位姿附近没有足够的地面证据；不代表 A* 出错。压缩体素若滤掉地面，不应放宽未知区保护，需要核实其他扫描来源。真机等待/转向状态、机身参考点、动态定位和计算延迟均未实测。

实现：grid.py 维护三态与足迹膨胀；planner.py 执行 A*、未知边界临时目标与路径简化；decision.py 融合 Lab1 的候选方向和净空规则，并处理路径失效和到达保持。没有 ROS 2 或界面依赖。当前版本不包含运动控制、动态障碍跟踪或 SLAM。
