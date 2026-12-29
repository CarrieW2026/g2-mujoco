# Rev E 本地改动与新 main 的冲突对照（2026-12-28）

- **本地版**：分支 `feat/scoop-b320` 上我的 Rev E 改动（提交 `0416da2`）。用一个开关 `LAYOUT=revE/revD` 切换两套布局，默认 Rev E。
- **上游版**：`origin/main` 的 PR #24（`e555c5f`，“按环境变量设置布局”）。布局默认值还是 Rev D，但料斗、料斗底座、垫高箱子、料箱位置、房间大小都可以用环境变量单独改；计划文件会记下它用的布局，`replay.py` 回放时按计划重建。
- **冲突原因**：两边改的是 `sim/g2_model.py` 里同一段“布局数值”，写法不同。本地版把 Rev E 数值直接写死在 `if REV_E:` 里；上游版把默认值改名为 `*_DEFAULT`，再套一层环境变量覆盖。其余 66 个提交（运行器、刹车、连续动作规划、平衡和力矩检查）跟我的改动不重叠，已自动合并。

冲突一共 6 处：`g2_model.py` 5 处，`plan_scoop.py` 1 处。每处我都选了“两边都保留”的写法：

| # | 位置 | 本地版 | 上游版 | 合并后（建议） |
|---|---|---|---|---|
| 1 | `g2_model.py` 料斗、底座、垫高箱子 | `if REV_E:` 写死 Rev E 数值；垫高箱子用 `riser_half=(11.5, 9.9)`（以料斗中心为准的半宽） | `HOPPER_*_DEFAULT`（Rev D 数值）+ 环境变量覆盖；垫高箱子改成 `HOPPER_RISER = dict(w, front, rear)`（宽、前面 y、后面 y） | 保留上游的环境变量机制，`LAYOUT` 只决定 `*_DEFAULT` 用哪套。Rev E 垫高箱子换成上游写法：`w=23, front=130.2, rear=150.0`，跟原来 `(11.5, 9.9)` 是同一个箱子 |
| 2 | `g2_model.py` 吊臂立柱位置 | Rev E 默认值 17.55 / 13.6 / 后侧 11.0 | 默认 19 / 15；后侧距离只在设了 `JIB_POST_DY_REAR_IN` 时才有 | Rev E 用本地数值，Rev D 用上游写法 |
| 3 | `g2_model.py` 料箱高度和位置 | Rev E 默认 48 in 高，面 x=157.2，中线 y=76.8，40×48 | 默认 30 in，132 / 64，48×48，可用环境变量改 | 保留上游的环境变量；默认值按 `LAYOUT` 选 |
| 4 | `g2_model.py` `jib_points` 后立柱 | `post_dy_rear` 必须有 | 没有就用前侧距离 | 用上游写法（两种布局都适用） |
| 5 | `g2_model.py` 垫高箱子几何体 | 按 `riser_half` 画 | 默认画法保持旧代码不变，改过才用 `riser_footprint()` | 用上游写法；Rev E 一律走 `riser_footprint()` |
| 6 | `plan_scoop.py` 计划文件的 `layout` 记录 | 加了 `rev=`（哪套布局） | 加了 `cell_options()` 和连续动作的起点 | 两边都加 |

另外补了 1 处没标冲突、但合并后会出错的地方：`sim_inputs.py` 读的 `riser_half` 已经没有了，改成读 `riser_footprint()`。

## 验证

- 合并前后各建一次模型，逐个比较所有固定几何体的位置、尺寸和朝向：Rev E（料斗上方有吊梁和吊臂，立柱在前右）、Rev E（立柱在后右）、Rev D，**3 种都完全一样**。
- 测试结果见下一节。

## 决定（2026-12-28）

**默认用 Rev E。** Rev D 已经过时，但保留，以防再次需要（`LAYOUT=revD`）。测试是按 Rev D 写的，`sim/conftest.py` 让测试在没设 `LAYOUT` 时自动用 Rev D。

## 当时的选项：默认布局

上游作者（PR #24）特意让**默认布局保持 Rev D 不变**，这样已经提交的计划文件（`out/bimanual_plan.json` 等）和测试结果一个字都不变。Rev E 要靠环境变量一个个设。

你之前定的是 **Rev E 作为默认布局**。合并后我按你的决定保留了 Rev E 默认，代价是：

- 上游新加的测试（`test_layout.py`、`test_body_load.py`）、抓夹的计划和连续舀取的计划都是按 Rev D 写的，要加 `LAYOUT=revD` 才能跑。
- 推回 GitHub 以后，Jason 那边不设 `LAYOUT` 就会默认用 Rev E。

可选：
- **A. 保持 Rev E 默认**（现在的合并版）。让测试文件自己固定成 `LAYOUT=revD`，这样不设环境变量也能通过。
- **B. 改回 Rev D 默认**，跟上游一致，用 Rev E 时设 `LAYOUT=revE`。
