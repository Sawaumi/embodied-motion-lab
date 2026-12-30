# 具身风味的程序化角色动画

输入已有蒙皮角色、世界状态与外部 Goal，实时生成玩家看起来可信、有表现力的全身动作。已有首个 Xbot 交互原型。

## 当前版本 · V10 急停与转身

打开 [v10.html](v10.html) 看 1.75 m/s 快走往返。试试「直角转弯」「原地转身」「侧身急停」和「正面急停」。在任意时刻按「掉头」或点地面改终点，可以观察同一个身体如何利用当前的支撑脚、速度与剩余体力改变路线。用「单帧」和 0.25× 看前脚制动、前掌转动与后脚跟上。

[使用与复测](docs/v10.md) · [真人参考与计步口径](docs/turning-references.md) · [V9 走跑与抓取](v9.html) · [V8 对照](v8.html)

```powershell
python build_v3.py --v10
./build-tools/run-test.ps1 turn
python experiments/check_rig.py --v10
```

## V9 · 走跑与抓取

打开 [v9.html](v9.html) 即可离线运行。默认目标是抓住前方 18 米的球。点「重置」重看，点「4.5 m 快走抓」或「原地抓」对比距离，再试「背后换球」和「冲刺急停」。在同一距离调低或调高时间权重，点「前往抓取」，观察角色对走、跑和伸手时机的选择。

目标、速度与手的任务可以中途改变。点「走跑」可连续试慢走、快走、慢跑和冲刺。持球后再点「走跑」会带球前进。点「暂停」和「单帧」看触地、腾空、伸手与抓住时刻。

[使用与复测](docs/v9.md) · [走跑参考](docs/running-references.md) · [审阅取舍及分步结果](docs/v9-review-response.md)

```powershell
python build_v3.py --v9
./build-tools/run-test.ps1 interaction
./build-tools/run-test.ps1 route
./build-tools/run-test.ps1 gait
python experiments/check_rig.py --v9
```

## V8 · 走近与抓取

打开 [v8.html](v8.html)，默认任务是「抓到身旁」。角色会走向前方 4.5 m 的橙球，边减速边伸手，抓住后将球收至身体右侧并停稳。点「重置」再看一次，点「近处抓取」对比原地伸手，也可以点地面换目标、拖球打断、调整球高和期望步速。保留「自由步行」和「接近触球」供对照。

[抓取决策与实测](docs/v8.md) 记录单目标接口、运动曲线与已知边界。构建用 `python build_v3.py --v8`，复测用 `./build-tools/run-test.ps1 grasp` 和 `python experiments/check_rig.py --v8`。

## V7 · 自由步行与触球

双击 [v7.html](v7.html) 即可离线运行。默认进入「接近触球」，拖动球或用 WASD 移球，角色触及后会松手。切到「自由步行」，点击「前进 3 m」观察落脚和承重，再试「连续步行」和「停步」。[V6](v6.html) 保留作对照。

从 [V7 实现记录](docs/v7.md) 顶部的 Review 16 接着看。[设计共识](docs/design.md) 说明动作目标，[V7 改版方案](docs/v7-plan.md) 记录早期评审，其中多项改造已完成。实时交互从 [live.js](src/live.js) 进入，[Whole](src/whole.js) 协调步态、支撑和出力，[Dynamics](src/dynamics.js) 求解姿态，[v3.js](src/v3.js) 将动作应用到骨骼。

在 Windows 项目根目录用 PowerShell、Python 3 和 Node.js 复测。构建会覆盖 v7.html，单独运行测试无需重建页面。

```powershell
python build_v3.py --v7
foreach ($name in 'stride7','tasks','comfort','interrupt','v7') {
    ./build-tools/run-test.ps1 $name
}
python experiments/check_rig.py --v7
& { $previous = $env:TEST_V7
    try { $env:TEST_V7 = '1'
          ./build-tools/run-test.ps1 horizon }
    finally { $env:TEST_V7 = $previous }
}
```

`check_rig.py` 抽检实际蒙皮的足底高度，未覆盖显示插帧和横向滑动。`horizon` 用恒高模型反推压力，读数与控制器实际压力分开解读。下一轮可结合侧视回放，同时观察快走时的水平速度起伏、骨盆升降和急停后的接步。

## 第四版 · 连续步态

双击 [v4.html](v4.html)，切换 V3 对照、连续步态、大步、收臂。对比摆脚速度、横向转移、屈肘和支撑正功。[实现与复核](docs/stride.md)。

## 主动跟随对照

打开 [主动跟随](v3.html#follow)，在同一球路切换原步序、低出力、出力与做功、上身减负。详见[方法与边界](docs/follow.md)。

## 第三版 · 追球与支撑

双击 [v3.html](v3.html) 离线运行。切换三个方向和远离、急停、折返、静止四种球路，观察迈步选择、质心、压力中心和左右脚负载。详见[实现、简化与测试](docs/v3.md)。

## 第二版 · 全身轨迹优化

双击 [v2.html](v2.html) 离线运行。选「八字」再点「并排」，可以暂停、慢放、拖动时间轴，或点击某一栏的模式名返回单视图。用「性能对比」测当前轨迹。详见[第二版实现和实测记录](docs/v2.md)。

## 运行第一版

双击 [index.html](index.html) 即可离线体验。拖动球或使用坐标滑块，点击背景并拖动以旋转视角。选远近、高低、八字轨迹后可以暂停，切换预判对比动作。

[原型实现记录](docs/prototype.md) 说明算法简化和测试情况。每完成一轮设计就用可运行场景检验，再把观察写回文档。

## 从这里继续

1. [设计共识与待定事项](docs/design.md) 记录前几轮讨论的结论与边界。
2. [移动球与方向性运动余量](docs/reach-reserve.md) 给出数学定义、求解接口、数值例和失败条件。
3. [开发顺序与验收场景](docs/plan.md) 从固定双脚的 Reach 原型开始。
4. 在项目根目录运行 `python experiments/reach_reserve.py`，只需 Python 标准库。它验证一维几何与代价，不是全身动画演示。

## 讨论记录

| 轮次主题 | 结论 | 状态 |
|---|---|---|
| 游戏目标 | 已有角色、外部 Goal、主观写实、允许辅助 | 已对齐 |
| 身体协调 | 分布式控制器与统一求解器结合，尽量减少整体动作状态机 | 已对齐 |
| 伸手够球 | 固定双脚验证连续协调，再接入改变支撑的规划 | 原型建议 |
| 人体偏好 | 将舒适度、关节协同、平衡和连续性写成可组合残差 | 待实现 |
| 可操作度 | 用未来接触点样本评估有方向的位移缺口 | 一维实验已验证，原型使用简化预测 |
| 伸手追球 v0.1 | 固定双脚，右手跟随球，预判可开关 | 浏览器已试运行 |
| [身体前向预测](docs/design.md#身体前向预测) | 区分目标、计划和执行后的预计状态，用反馈修正 | 架构提案，未实现 |
| [预测循环](docs/design.md#预测循环的更新顺序) | 共享旧预测、统一求解、有限轮修正、实际只走一步 | [一维实验](experiments/prediction_loop.py)，尚未接入演示 |
| [统一轨迹优化](docs/design.md#统一轨迹优化) | 优先联合求解多个时刻的全身运动，保留任务、接触决策与执行反馈 | [单步与三步对照](experiments/trajectory_reach.py)，尚未接入演示 |
| [姿态节点与接触](docs/contact-trajectory.md) | 直接求姿态，插值后联合修正手脚接触 | [二维 9 自由度实验](experiments/contact_trajectory.py)，尚未接入演示 |
| [解析消元对照](docs/reduced-reach.md) | 解析重建放进优化循环，保留整条链的姿态和运动代价 | [三组对照](experiments/reduced_reach.py)，尚未接入演示 |
| [第二版](docs/v2.md) | Xbot 右手追球、三种参数化、同步回放和计时 | [离线演示](v2.html)，已做浏览器测试 |
| [远距离追球与支撑切换](docs/step-plan.md) | 以混合 IK 为主，比较原地、左步和右步 | [原地支撑诊断](experiments/support.js)，迈步仍在设计中 |
| [接触顺序与可变时长](docs/step-plan.md#相位时间参数化) | 选择 B，按相位绑定规划节点，联合调整落点和时长 | [一维跨帧实验](experiments/phase_step.py)，未接入演示 |
| [质心与负载耦合](docs/load-transfer.md) | 由实际姿态轨迹约束压力中心，离地前允许反向预压 | [横向对照实验](experiments/load_transfer.py)，未接入演示 |
| [第三版](docs/v3.md) | 长时支撑预览与骨骼质心约束结合 | [离线演示](v3.html)，三个方向、四种球路，统一静止初态 |
| [连续步态](docs/stride.md) | 合并步间双支撑，按肩肘负担优化姿态 | [回放实验](experiments/stride.js) 与 [离线页面](v4.html) |
| [主动跟随](docs/follow.md) | 保持球路，用重建后的全身出力和支撑正功比较整段步序 | [策略实验](experiments/follow.js) 与 [地面反力复核](experiments/ground.js) |
| [竖直加速度对照](docs/launch.md#骨骼质心高度对照) | 同步序削减落地前加速度峰值，比较膝部代价 | [48 组回放](experiments/vertical.js) 与 V3 质心高度选项 |
| [末步与保持时长](docs/burden.md#同一起姿与末步选择) | 在固定球路上按全身负担重排末步，检查静止支撑 | [对照实验](experiments/comparison.js) 与 V3 末姿保持估算 |
| [V7 自由步行与触球](docs/v7.md) | 按当前动量预测落点，减轻定点步行时跨步过大导致的下坐 | [落地姿态回归](experiments/stride7.js)、[打断测试](experiments/interrupt.js) 与 [蒙皮抽检](experiments/check_rig.py) |
| [V8 走近与抓取](docs/v8.md) | 从目标可达性和接近速度决定支撑终点与伸手，接触后由手带动物体 | [抓取及打断回归](experiments/grasp.js) 与 [骨骼、蒙皮和插帧检查](experiments/check_rig.py) |
| [V9 走跑与抓取](docs/v9.md) | 角色按目标、时间权重与出力储备选择步态，接近、接触与收步共用身体状态 | [连续任务](experiments/interaction.js)、[走跑及改向](experiments/route.js) 和 [制动对照](experiments/gait.js) |

后续讨论按主题更新对应文档，在上表追加改变了什么、为何改变、证据在哪里。保留已确认目标与待验证提案的区别。这里保存设计摘要，未收录逐字聊天记录。


[右前方第四步复盘与携带目标](docs/effort.md) 记录固定球路和改变握持目标的反事实实验。

[身体负担评分原型](docs/burden.md) 记录持续轻触、追球和不同重量携带的候选对照。

[从静止追球，重力、惯性与接步](docs/launch.md) 记录变高质心与支撑功率实验。
