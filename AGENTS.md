# AGENTS.md · 工程约定

本文件供 AI 代理与协作者参考,记录本仓库的 **README 写作风格**(源自 `G:\Projects\知识库\README.md`)与项目常用命令。新写或改写文档时,请遵循此风格。

## README 风格规范

参照 SuperGokou/knowledgebases 的 README,本仓库 README 采用同一套「企业级技术文档」风格:

### 结构(自上而下,顺序固定)

1. **居中头部块** —— 用 `<div align="center">` 包裹:
   - `<h1>` 中英标题(`中文名 · ENGLISH-NAME`);
   - `<p><strong>` 一句话定位(粗体);
   - `<p>` 一段更具体的描述(2–3 句,讲清差异化)。
2. **徽章行** —— `<p align="center">`,一排 [shields.io](https://shields.io) 徽章,统一 `style=flat-square`,带 `logo`;涵盖语言、关键依赖、测试状态、里程碑、特别声明(如安全)。
3. **导航链接行** —— `<p align="center">`,用 ` · ` 分隔的关键入口(演示、设计稿、设计系统、文档)。
4. **GitHub Alert 提示块** —— 用 `> [!IMPORTANT]` / `> [!NOTE]` / `> [!WARNING]` / `> [!CAUTION]` 突出关键约束(本项目首块必为**激光安全声明**)。
5. **正文小节**(按需):`项目定位` → `演示/Demo`(表格)→ `系统架构`(mermaid)→ `核心能力`(表格)→ `技术栈`(表格)→ `快速开始` → `项目结构`(code tree)→ `开发与质量门禁` → `Roadmap`(勾选列表)→ `文档`。
6. **居中 footer** —— `<p align="center"><strong>` 一句凝练口号收尾。

### 表达约定

- **语言**:正文全中文;标识符、命令、字段名、协议名保留英文原文。
- **语气**:精确、克制、工程化;**诚实区分「已实现」与「规划中」**,不夸大、不营销。
- **图**:架构与流程优先用 **mermaid**(`flowchart` 画数据流,`sequenceDiagram` 画时序,带 `autonumber`)。
- **表格优先**:能力、指标、技术栈、API、限额等一律用表格,列名统一(如 `领域 | 已实现能力`、`层 | 技术 | 职责`)。
- **命令**:给出可直接复制的代码块,标注 shell(`bash` / `powershell`);路径用仓库相对路径并做成 Markdown 链接。
- **Roadmap**:`- [x]` / `- [ ]` 勾选列表,里程碑加粗(`**M1**`)。
- **无 emoji**:图标/强调用文字、徽章或符号(`·` `→` `×`),不用 emoji。
- **数字要有出处**:指标(命中率、RMS、测试数等)以最近一次本地验收为准,并在「质量门禁」小节写明验收结论。

### 徽章配色参考(flat-square)

`Python 3776AB` · `NumPy 013243` · `pytest 2ca44f(绿)` · `three.js 000000` · `Figma F24E1E` · `里程碑 4285F4` · `安全/警示 F59E0B`。

## 项目常用命令

```bash
python -m pip install -r requirements.txt
python -m sim.demo                                   # 跑一局,打印指标
python -m sim.demo --seed 3 --viz runs/demo.gif      # 存 3D 录屏
python -m sim.demo --export site/assets/sim_run.json --insects 14  # 导出 WebGL 轨迹
python -m pytest -q                                  # 单元测试(当前 23 项)
python -m http.server 8099 --directory site          # 起演示站;/render/ 为 WebGL 3D
```

## 关键约定

- **激光安全**:任何激光相关代码/文档只针对 <5mW 演示;不实现、不鼓励真实灭杀激光。
- **信息边界**:控制器只用自己的传感器标定 + 带噪检测,**禁止读取仿真 ground truth**(保证 sim-to-real 可迁移)。
- **坐标系**:世界右手系 +Z 朝上;相机 CV 约定(+Z 光轴、+X 右、+Y 下);WebGL 侧统一 z-up → y-up 重映射。
- **设计系统**:HUD 演示站与 Figma 稿共用 `site/DESIGN.md`("FIRE CONTROL")的配色/字体/图标,改设计先改它。
