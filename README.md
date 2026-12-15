# Cone Track Challenge — 锥桶赛道高仿真自动驾驶挑战

基于 FZU-ZCC-ADS-Lab 实车标定物理的 2D 锥桶赛道自动驾驶挑战仿真环境：从起点静止出发，仅凭车载原始传感器（激光雷达、IMU、里程计）输出舵机与电调 PWM，逆时针跑完 2 圈并冲过终点线。

> 本仓库采用**「物理与传感器内核黑盒 + 赛道数据开放」**形态发布：车辆物理、传感器模型与裁判封装为 `.pyc` 黑盒，6 条赛道数据（理想赛道 `AC` / `BD` + 实车赛道 `real_1121` / `real_1206`）、验收脚本与基础参数文件开放。

---

## 环境要求与安装

> **注意**：黑盒模块包含原生扩展（`.pyd`）与字节码（`.pyc`），**需使用 Windows x64 + Python 3.14.x 运行**（详见 `PYTHON_VERSION.txt`）。

```bash
pip install -r requirements.txt
```

运行最小示范控制器完成环境校验：

```bash
python -m homework.cone_track.accept homework.cone_track.baseline --seeds 2 --tracks A real_1206 --png out
```

---

## 仓库结构

```text
cone-track-challenge/
├── README.md
├── PYTHON_VERSION.txt
├── requirements.txt
├── common/
│   └── params.py                 # 实车几何与基础参数
├── vehicle/
│   └── speed_loop.py             # 速度闭环参考实现
├── simulation/fastsim/
│   └── esc_plant.pyc             # [黑盒] 电调驱动模型
└── homework/cone_track/
    ├── 说明.md                    # 任务说明、接口、坐标系与规则
    ├── accept.py                 # 分组验收、轨迹出图与回放/视频导出工具
    ├── video_template.py         # 浅色主题视频模板（路径按速度着色 + 3 核心同步图表）
    ├── baseline.py               # 最小接口示范控制器
    ├── tracks.py                 # 赛道加载与分组接口
    ├── tracks/                   # [开放] 6 条赛道数据（JSON）
    │   ├── A.json / C.json       #   AC 组
    │   ├── B.json / D.json       #   BD 组
    │   ├── real_1121.json        #   real 组
    │   └── real_1206.json        #   real 组
    ├── _latcore.pyd              # [黑盒] 底盘横向动力学核心
    ├── chassis.pyc               # [黑盒] 车辆底盘物理
    ├── sensors.pyc               # [黑盒] 传感器模型
    ├── sim.pyc                   # [黑盒] 主仿真循环
    └── judge.pyc                 # [黑盒] 裁判
```

---

## 核心任务与接口

提交一个导出 `Controller` 类的 Python 模块，仅使用四个传感器与控制回调（**禁止读取赛道文件或仿真内部状态**）：

```python
class Controller:
    def on_scan(self, m): ...      # 激光雷达, 标称 12 Hz
    def on_imu(self, m): ...       # IMU, 100 Hz
    def on_encoder(self, m): ...   # 里程计, 50 Hz
    def control(self, t):          # 20 Hz 控制周期
        return servo, esc          # 舵机刻度 (21~141), 电调 PWM (1300~1680)
```

完整接口定义、坐标系、规则与 ROS2 话题对照见 **[homework/cone_track/说明.md](homework/cone_track/说明.md)**。

---

## 验收方式与标准

按 `AC`、`BD`、`real` 三组共 6 条赛道统一验收（支持同时导出轨迹图、验收 JSON、回放模板与浅色速度着色视频）：

```bash
python -m homework.cone_track.accept <你的模块路径> --tracks AC BD real --seeds 10 --png out/accept --json out/accept.json --video out/video
```

- **通过门槛**：总通过率需达到 **70% 及以上**（默认 6 赛道 × 10 种子 = 60 局中至少完赛 42 局）。
- **成绩排序**：达到通过率门槛后，依次比较**完赛率**、**两圈综合成绩时间（两圈用时 + 黄胶带压线罚时，每圈压线 +10 s）**与**离障最近安全余量**。技术路线完全开放，无标准答案。
- **视频模板二次渲染**：`--video`（或 `--replay out/replay`）会为每条赛道导出代表局的 `*.replay.json` 模板数据，也可直接用内置浅色模板独立重渲染或自行修改 `video_template.py`：

```bash
python -m homework.cone_track.video_template out/video/A.replay.json -o out/video/A.mp4
```
