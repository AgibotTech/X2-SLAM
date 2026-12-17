# ICP 配准与局部验证

适用版本：RTAB-Map 0.23.7。完整构建脚本自动应用 `icp-normal-angle.patch` 和 `local-icp-fallback.patch`。

点到平面 ICP 使用 `Icp/MaxCorrespondenceAngle` 控制对应点的表面法向夹角；`Icp/MaxRotation` 控制位姿旋转修正上限。两个角度以弧度为单位。

| 参数 | 建图配置 | 作用 |
|---|---:|---|
| `Icp/MaxCorrespondenceAngle` | 0.6（约34°） | 法向一致性筛选 |
| `Icp/MaxRotation` | 0.3（约17°） | 旋转修正上限 |
| `Icp/MaxTranslation` | 0.3 m | 平移修正上限 |
| `Icp/CorrespondenceRatio` | 0.225 | 有效对应比例下限 |

`Icp/MaxCorrespondenceAngle` 默认值为 -1，沿用 `Icp/MaxRotation` 作为法向夹角条件；0 表示禁用法向夹角筛选。建图配置仅放宽法向夹角，仍检查匹配距离、有效对应比例、位姿修正量和图优化一致性。定位使用默认兼容行为。

补丁增加了核心类成员；更新已有环境时应重新构建 RTAB-Map 核心库及其依赖程序，再重新启动节点。`--slam-only` 不会更新外部核心库。

## 局部雷达补充验证

`local-icp-fallback.patch` 提供 `RGBD/LocalIcpFallback`，默认 `false`，建图启动配置设为 `true`。

纯 ICP 建图开启空间近邻检测时，视觉候选因内点不足被拒绝，可使用同一次建图的里程计相对位姿补充雷达验证。候选须满足：

- 原始位姿和优化位姿均有效，且来自同一次建图。
- 两套位姿计算的候选距离均不超过 `min(RGBD/LocalRadius, 2 m)`，朝向差均不超过 `min(RGBD/ProximityAngle, 45°)`。
- 里程计与优化图的相对位姿分歧不超过 `min(Icp/MaxTranslation, 0.3 m)` 和 `min(Icp/MaxRotation, 0.3 rad)`；这些上限必须启用。

补充验证保留 ICP 对应比例、匹配距离、位姿修正量和整图一致性检查。跨建图会话、定位模式、距离过远或朝向不一致的候选不使用此通道。

`RGBD/ProximityAngle` 配置以度为单位，RTAB-Map 内部转为弧度；调用补充验证时显式转换回度。

`[Local ICP fallback]` 日志记录门控跳过原因，并区分通过 ICP 的提议与被 ICP 拒绝的提议；通过提议仍需图优化验证。局部子图匹配失败日志包含候选节点编号和子图位姿数量。
