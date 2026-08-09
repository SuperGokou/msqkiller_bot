<div align="center">
  <h1>数据链激光打蚊系统 · MSQ-KILLER</h1>
  <p><strong>多传感器数据链 + 强化学习调度 + 昆虫识别的分布式激光打蚊系统</strong></p>
  <p>摄像头(方位)与雷达(距离/多普勒)异构融合出精确 3D 空间模型,多激光节点「A 导 B 导 C 射击」由最近的一把开火。仿真优先,先在虚拟世界跑通再迁移硬件。</p>
</div>

<p align="center">
  <a href="https://www.python.org/"><img alt="Python 3.13" src="https://img.shields.io/badge/Python-3.13-3776AB?style=flat-square&logo=python&logoColor=white"></a>
  <a href="https://numpy.org/"><img alt="NumPy" src="https://img.shields.io/badge/NumPy-2.x-013243?style=flat-square&logo=numpy&logoColor=white"></a>
  <a href="https://scipy.org/"><img alt="SciPy" src="https://img.shields.io/badge/SciPy-1.x-8CAAE6?style=flat-square&logo=scipy&logoColor=white"></a>
  <a href="https://docs.pytest.org/"><img alt="tests 23 passed" src="https://img.shields.io/badge/pytest-23%20passed-2ca44f?style=flat-square"></a>
  <a href="https://threejs.org/"><img alt="three.js WebGL" src="https://img.shields.io/badge/three.js-WebGL-000000?style=flat-square&logo=threedotjs&logoColor=white"></a>
  <a href="https://www.figma.com/design/mhiSO7t74AU5TpjDyBR07I"><img alt="Figma Design" src="https://img.shields.io/badge/Figma-HUD%20Deck-F24E1E?style=flat-square&logo=figma&logoColor=white"></a>
  <img alt="Milestone M0" src="https://img.shields.io/badge/Milestone-M0%20Shipped-4285F4?style=flat-square">
  <img alt="Laser <5mW" src="https://img.shields.io/badge/Laser-%3C5mW%20%E5%AE%89%E5%85%A8-F59E0B?style=flat-square">
</p>

<p align="center">
  <a href="site/index.html"><strong>HUD 演示站</strong></a>
  ·
  <a href="site/render/index.html">WebGL 真实 3D</a>
  ·
  <a href="https://www.figma.com/design/mhiSO7t74AU5TpjDyBR07I">Figma 设计稿</a>
  ·
  <a href="site/DESIGN.md">设计系统</a>
  ·
  <a href="AGENTS.md">工程约定</a>
</p>

> [!WARNING]
> 本项目**仅使用 <5mW 可见激光笔**(只「指」不「杀」),用于演示识别、定位、数据链与调度。真实灭杀激光(数 W 级)有致盲/火灾风险,**超出本项目范围**。架构上预留高功率模块与硬件联锁接口,但本期不接入。请勿将本代码用于任何指向人/宠物或不安全场景的激光控制。

## 项目定位

把「感知」与「决策」彻底分层,并让**互补的传感器互相补齐彼此的短板**:

- **摄像头**测量精确的**方位**(bearing),但没有深度;
- **雷达**测量精确的**距离**与径向速度(多普勒),但角度很粗;
- 信息式异构融合后,摄像头钉死横向误差、雷达钉死距离误差,得到一个**厘米级的 3D 空间模型**——这就是「空间建模/量化」的核心;
- 全局 3D 航迹 + **雷达锁定**驱动**歼-15 式火控**:视觉发现 → 雷达锁定 → 提前量拦截 → **最近的激光**开火;
- 决策层当前是贪心基线,是后续**强化学习**要打败的基准线。

当前 M0 交付的是 **Tier-1 抽象快仿真** + 多传感器融合 + 多激光最近开火的完整闭环,以及配套的 HUD 演示站、WebGL 真实蚊子渲染与 Figma 设计稿。

## 演示

| 资源 | 位置 | 用途 |
|---|---|---|
| HUD 演示站 | [`site/index.html`](site/index.html) | 防务级火控台风格的 12 屏项目演示(纯 HTML/CSS/JS) |
| WebGL 真实 3D | [`site/render/`](site/render/index.html) | three.js 真实蚊子 + 真实飞行,回放仿真真实轨迹 |
| Figma 设计稿 | [Figma](https://www.figma.com/design/mhiSO7t74AU5TpjDyBR07I) | 与演示站同源的可编辑 HUD 设计系统(12 帧) |
| 仿真录屏 | [`site/assets/demo.gif`](site/assets/demo.gif) | matplotlib 3D 交战录屏 |

> [!NOTE]
> WebGL 3D 页面需要通过本地服务器打开(它要 `fetch` 加载仿真轨迹 JSON,`file://` 直接双击会被浏览器安全策略拦截)。双击仓库根目录的 **`serve.bat`** 即可常驻启动,或运行 `python -m http.server 8099 --directory site`,然后访问 <http://localhost:8099/> 与 <http://localhost:8099/render/>。

## 系统架构

数据链交战链路(A 导 B 导 C 射击):

```mermaid
flowchart LR
    CAM["摄像头 A/B/C<br/>精确方位 bearing"]
    RDR["雷达 R1/R2<br/>距离 + 多普勒"]
    FUSE["数据链融合<br/>方位 × 距离 → 精确 3D<br/>perception/fusion.py"]
    TRK["多目标跟踪 EKF<br/>全局航迹 + RADAR LOCK"]
    DEC["决策层 RL / 贪心<br/>最近激光分配 + 提前量拦截"]
    LAS["激光节点 LAS_1/2/3<br/>最近的一把开火"]
    TGT(("目标<br/>蚊 / 蝇 / 蟑"))

    CAM --> FUSE
    RDR --> FUSE
    FUSE --> TRK --> DEC --> LAS
    TGT -. 被探测 .-> CAM
    TGT -. 被探测 .-> RDR
    LAS == 激光打击 ==> TGT
```

单目标交战时序(歼-15 式火控):

```mermaid
sequenceDiagram
    autonumber
    participant V as 摄像头(视觉)
    participant R as 雷达
    participant F as 数据链融合
    participant K as 跟踪器(EKF)
    participant D as 决策层
    participant L as 最近激光
    V->>F: 发现目标(bearing)
    R->>F: 距离 + 多普勒 → RADAR LOCK
    F->>K: 融合 3D 测量(~10–18 cm RMS)
    K->>D: 全局航迹 + 锁定状态
    D->>D: 把目标分配给最近的空闲激光
    D->>L: 提前量瞄准(lead-pursuit,补偿云台 slew)
    L->>L: 已雷达锁定 → 授权开火
    L-->>K: 光斑驻留达标 → 命中 · 目标消除
```

## 核心能力

| 领域 | 已实现能力 |
|---|---|
| 多摄像头感知 | 针孔投影 + FOV 门限 + 像素噪声 + 漏检;多相机三角定位求 3D |
| 雷达感知 | 距离 + 径向速度(多普勒)+ 粗角度 + 覆盖锥;单雷达即可 3D 播种 |
| 异构融合 | 信息式融合:摄像头 `(I−ddᵀ)` 横向约束 + 雷达 `uuᵀ` 距离约束 → 精确 3D |
| 雷达锁定 | 任一雷达贡献该目标 → 航迹标 `RADAR LOCK`,火控授权门限 |
| 多目标跟踪 | 恒速卡尔曼滤波 + 最近邻门控关联 + 航迹确认/消亡 |
| 多激光最近开火 | 每个目标分配**最近的空闲激光枪**,击杀分散在多把枪上 |
| 火控解算 | 迭代 lead-pursuit,预测云台 slew 时间后的拦截点 |
| 双层仿真 | Tier-1 抽象快仿真(训 RL)+ Tier-2 数字孪生(训识别,规划中) |
| 可量化 | 定位 RMS(cm)、雷达锁定率、逐激光击杀归因、吞吐 steps/s |
| 可视化 | matplotlib 3D 录屏 · WebGL 真实蚊子 · HUD 演示站 |

### 关键指标(默认场景,3 摄像头 + 2 雷达 + 3 激光,多种子)

| 指标 | 数值 |
|---|---|
| 命中率 | 100%(5 seeds) |
| 平均击杀时延 | ~0.76–0.85 s |
| 融合 3D 定位 | ~10–18 cm RMS(摄像头 + 雷达) |
| 雷达锁定率 | ~72–81% 确认航迹时间 |
| 仿真吞吐 | ~880–1800 steps/s |
| 单元测试 | 23 passed |

## 技术栈

| 层 | 技术 | 职责 |
|---|---|---|
| 仿真核心 | Python 3.13、NumPy、SciPy | 世界/昆虫飞行模型/传感器数学模型/几何 |
| 感知融合 | 自研 EKF + 信息式融合 | 三角定位、异构融合、多目标跟踪 |
| 决策 | 贪心基线(M0)→ PettingZoo + PPO/QMIX(M2) | 最近激光分配 + 提前量;后续 RL 调度 |
| 可视化 | Matplotlib 3D、three.js / WebGL | 录屏动画、真实蚊子实时渲染 |
| 演示站 | 原生 HTML / CSS / JS | 防务级 HUD 火控台,零依赖 |
| 设计 | Figma(code → design) | 与演示站同源的可编辑设计系统 |
| 质量 | pytest | 几何/传感/跟踪/融合/环境单元测试 |
| 后续硬件 | Jetson Orin Nano · ESP32 · TI 毫米波雷达 | 边缘大脑 + 云台/激光执行(规划) |

## 快速开始

### 前置要求

- Python 3.11+(开发使用 3.13);
- Windows PowerShell / bash 均可;
- 浏览器(看演示站与 WebGL 3D)。

### 安装与运行仿真

```bash
git clone https://github.com/SuperGokou/msqkiller_bot.git
cd msqkiller_bot

python -m pip install -r requirements.txt      # numpy scipy matplotlib pyyaml pytest

python -m sim.demo                              # 无头跑一局,打印命中/定位/锁定/逐激光归因
python -m sim.demo --seed 3 --viz runs/demo.gif # 另存 3D 交战动画
python -m sim.demo --export site/assets/sim_run.json --insects 14   # 导出 WebGL 轨迹

python -m pytest -q                             # 23 项单元测试
```

### 打开演示站与 WebGL 3D

```bash
python -m http.server 8099 --directory site
# 然后浏览器打开:
#   http://localhost:8099/          HUD 演示站(12 屏)
#   http://localhost:8099/render/   WebGL 真实蚊子 3D
```

> Windows 下可直接双击仓库根目录的 `serve.bat`,它会常驻启动服务器并自动打开浏览器。

## 项目结构

```text
.
├── sim/                 # Tier-1 抽象仿真
│   ├── world.py         # 世界:边界、步进、RNG
│   ├── insects.py       # 蚊/蝇/蟑飞行模型
│   ├── sensors.py       # 摄像头(方位)+ 雷达(距离/多普勒)+ 激光云台
│   ├── geometry.py      # 投影、三角定位、az/el、拦截几何
│   ├── env.py           # Gym 风格环境(多摄像头 + 多雷达 + 多激光)
│   └── demo.py          # 入口:指标、录屏、WebGL 轨迹导出
├── perception/          # 感知
│   ├── fusion.py        # 摄像头 + 雷达信息式异构融合(空间建模量化)
│   └── tracking.py      # 恒速卡尔曼多目标跟踪 + 雷达锁定
├── rl/                  # 决策层
│   └── baseline_greedy.py  # 融合→跟踪→最近激光分配→提前量开火(RL 基准线)
├── viz/                 # matplotlib 3D 录屏
├── tests/               # 几何/传感/跟踪/融合/环境单元测试
├── configs/default.yaml # 场景:3 摄像头 + 2 雷达 + 3 激光
├── site/                # 演示站
│   ├── index.html       # HUD 火控台 12 屏
│   ├── render/          # three.js WebGL 真实蚊子
│   ├── DESIGN.md        # 设计系统("FIRE CONTROL")
│   └── assets/          # demo.gif · sim_run.json · 配图
├── serve.bat            # 一键常驻本地服务器
├── AGENTS.md            # README 风格与工程约定
└── requirements.txt
```

## 开发与质量门禁

```bash
python -m pytest -q
python -m sim.demo --seed 0
```

本 README 更新时的本地验收:**23 unit tests passed**(几何投影、三角定位、卡尔曼、雷达/融合、命中判定、整局回归);默认场景 5 个随机种子 **100% 命中**,逐激光击杀分散在 LAS_1/2/3,融合定位 ~10–18 cm RMS,雷达锁定率 ~72–81%。

## Roadmap

- [x] **M0** 抽象仿真骨架 + 贪心基线(world / insects / sensors / 三角定位 / 卡尔曼 / 命中)
- [x] **M0+** 多摄像头 + 多雷达异构融合、雷达锁定、多激光最近开火、WebGL 真实蚊子
- [ ] **M1** 数据链融合升级:Stone Soup(GNN/JPDA)+ 消息总线 + 显式 A→B→C handoff
- [ ] **M2** 强化学习调度:PettingZoo 多智能体环境 + PPO/QMIX,打败贪心基线(核心创新)
- [ ] **M3** 识别数字孪生:Webots + YOLOv11 检测分类 + 翅频识别
- [ ] **M4** 安全层:人/宠物禁射联锁 + geofence + 数据链遥测大屏
- [ ] **M5** 硬件 bring-up:Jetson + ESP32 云台 + <5mW 激光笔,sim-to-real

## 文档

- [设计系统 `site/DESIGN.md`](site/DESIGN.md):HUD 火控台配色、字体、图标系统与装饰语汇;
- [工程约定 `AGENTS.md`](AGENTS.md):README 写作风格规范与项目常用命令;
- 参考实现:Intellectual Ventures Photonic Fence、[Ildaron/Laser_control](https://github.com/Ildaron/Laser_control)、[Nassif101/Mosquito-Laser-Defence-Turret](https://github.com/Nassif101/Mosquito-Laser-Defence-Turret)。

---

<p align="center">
  <strong>摄像头给方位 · 雷达给距离 · 数据链融合出 3D · 最近的激光开火。</strong>
</p>
