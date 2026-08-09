# DESIGN SYSTEM — “FIRE CONTROL” (MSQ-KILLER 演示站)

防务级 HUD / 火控台美学。目标:看起来像一台真实的雷达-激光火控仪器面板,
而不是一套 AI 生成的霓虹模板。**零 emoji**,所有图标为统一风格的细线 SVG。

## 1. 调性
- 关键词:仪器、遥测、克制、精密、磷光 CRT。
- 反面清单(禁止):emoji 当图标、千篇一律三栏卡片、彩虹堆叠、街机像素、居中万物、stock 照片直贴。

## 2. 配色(单色磷光为主)
| token | 值 | 用途 |
|---|---|---|
| `--bg` | `#07090C` | 仪器近黑底 |
| `--panel` | `#0B0F13` | 面板 |
| `--line` | `rgba(126,160,168,.16)` | 发丝网格 / 边框 |
| `--amber` | `#FFB000` | 主磷光:标题、读数、系统色 |
| `--green` | `#38E08A` | 状态:LOCK / 正常 / 正向 |
| `--red` | `#FF3B3B` | 火控:激光、告警 |
| `--dim` | `#7E8A8F` | 次要标签 |
| `--ink` | `#D6E0E2` | 正文亮字 |

磷光发光仅用于关键 amber 元素:`text-shadow: 0 0 8px rgba(255,176,0,.35)`,克制。

## 3. 字体
- 显示/拉丁正文:**Saira**(技术感无衬线,紧凑)。
- 遥测/标签/数据:**Share Tech Mono**(HUD 经典等宽)。
- 中文:**Noto Sans SC**,字距收紧。
- 不用 Orbitron / Rajdhani 等被滥用的"赛博"字体(那是 AI 味来源之一)。

## 4. 装饰语汇(成体系才不像模板)
- 四角 HUD 括号框 `⌐ ¬ L 」`。
- 每屏统一 chrome:顶部 `SECTOR 0X // NAME … AZ/EL … STATUS: NOMINAL`(打字机效果),底部刻度尺 + 系统号,右下大号扇区水印。
- 准星 reticle + 方位环 + 测距刻度;雷达单色扫描。
- 分段条 `▮▮▮▮▮▯▯`、径向仪表、刻度尺作为数据可视化。
- 极淡发丝网格 + 极淡扫描线(非街机)。

## 5. 图标系统
24×24 网格,`stroke=currentColor; fill:none; stroke-width:1.5`,圆角端点。
一套 `<symbol>` 雪碧图:radar / camera / laser / cpu / target / shield / link / wave / chip / mosquito。
全部同一笔触 = 成套,杜绝 emoji。

## 6. 编排
- 非对称:左竖排 rail(扇区号 + 竖排标签),内容偏置,不居中堆叠。
- 每屏是一块"控制台屏幕":统一外框 + 内部布局各异。

## 7. 动效(克制、有目的)
- 准星锁定、单色雷达扫描、状态点闪烁、顶栏打字机、分段条填充、数字滚动、数据链虚线流动 + 行进光点、入场"acquire"。
- 尊重 `prefers-reduced-motion`。
