# 许可证与发布检查

**简体中文** | [English](LICENSES.md)

本项目计划作为 AgiBot X2 SLAM 解决方案公开发布，**目前尚未完成发布审核**。
本文件是许可清单与审核记录，不是对整仓库或镜像的统一授权，也不改变已有上游许可。
贡献署名不等于版权归属；原创代码的权利人及对外授权范围须由公司确认。

根目录 [LICENSE](LICENSE) 存放木兰宽松许可证第 2 版文本，拟**仅用于 AgiBot 原创代码和文档**，版权归属和授权仍待确认；
FAST-LIO、RTAB-Map、3D-BBS、Scan Context、Livox、OpenCV 等第三方部分仍适用各自许可，
清单见 [THIRD_PARTY_NOTICES-cn.md](THIRD_PARTY_NOTICES-cn.md)。根 LICENSE 的存在不改变下文
各组件尚待确认的事项，也不构成对第三方代码的重新授权。

## 已有声明

| 范围 | 当前可核对的声明 | 原文或声明位置 | 待确认事项 |
|---|---|---|---|
| `src/fast_lio/` | GPL v2 全文；初始提交 `b06aa48` 的包字段为 `GPL-2.0` | [许可原文](src/fast_lio/LICENSE)、[包字段](src/fast_lio/package.xml) | 准确上游版本及 `only` / `or-later` 选项尚未核实 |
| `src/fast_lio/include/ikd-Tree/` | GPL v2 全文 | [许可原文](src/fast_lio/include/ikd-Tree/LICENSE) | 实际上游 revision 和适用版本选项待核实 |
| FAST-LIO 内嵌 LOAM、IKFoM 文件 | 部分文件保留 BSD-3-Clause 声明 | 文件头，例如 [`laserMapping.cpp`](src/fast_lio/src/laserMapping.cpp) 及相关头文件 | 保留独立声明，不把全部文件统一改成 GPL |
| `src/3d_bbs/` | MIT | [许可原文](src/3d_bbs/LICENSE) | 保留原文和版权；内嵌第三方内容还需分别核对 |
| `patches/rtabmap_sync/` | 文件级 BSD-3-Clause 声明 | `stereo_sync.cpp`、`stereo_sync.hpp` 文件头 | 保留原作者、许可和免责声明；修改说明按适用条款处理 |
| `src/fastlio_pcd_localization/`、`src/fastlio_bbs_localization/` | 包字段声明 MIT，目录暂无独立 LICENSE | [PCD 包字段](src/fastlio_pcd_localization/package.xml)、[BBS 包字段](src/fastlio_bbs_localization/package.xml) | 来源、版权及授权范围待核对，不以其他组件的 MIT 文本替代 |
| `src/fastlio_scancontext/` | 包字段声明 Apache-2.0，目录暂无独立 LICENSE | [包字段](src/fastlio_scancontext/package.xml)；`nanoflann.hpp` 等保留独立第三方声明 | 补齐来源与适用许可材料，不能把内嵌内容统一改成 Apache-2.0 |
| 外部 RTAB-Map、Livox、OpenCV 等 | 需以实际使用版本的 LICENSE/NOTICE 为准 | 随对应交付保留 | 不用本仓库元数据替代 |

许可名称是现有记录，不代表所有来源、授权范围或兼容性问题已解决。
GPL 全文中的使用示例不能代替权利人对具体代码作出的版本选择；本次不擅自增加 `or-later` 或升级许可证。

### fast_lio 元数据修正

2026-09-22 将 `src/fast_lio/package.xml` 的 `BSD` 恢复为历史已有的 `GPL-2.0`，
依据是本地 GPL v2 许可全文及初始提交记录。这是修正包级描述，不是重新授权，
也不取消其中 BSD 文件的原许可。

现有扁平导入历史尚不足以确定完整上游 fork/commit 及 `only` / `or-later` 授权选项。
暂保留历史 `GPL-2.0` 写法；公开前根据实际来源确定准确标识，不擅自补 `or-later` 或升级 GPL。
GPL 全文末尾的使用示例不能代替权利人针对本代码作出的版本选择。

## 二进制快照与外部依赖

| 内容 | 交付范围与处理 |
|---|---|
| `deploy_deps/host_usr_local_opencv_livox.tar.gz` | 随 Git 保存的 OpenCV/Livox 头文件和二进制快照，不包含对应依赖源码。实际组件、版本、许可、NOTICE 和适用源码交付范围仍需审核；SHA256 校验不证明再分发授权 |
| 外部 Livox、RTAB-Map、vision_opencv 等源码 | 由使用者按照 README 的依赖步骤另行取得；遵循实际版本及内嵌依赖的授权 |
| SDK、容器基底、ROS 和 GPU/系统环境 | 依实际取得方式和最终交付内容适用各自条款，本文件不重新授权 |

当前不提供成品镜像。如以后交付镜像、安装环境或编译产物，需要另外核对其中实际包含的组件，不能把源码仓库的说明当成完整二进制交付材料。

## 公开前待办

- [ ] 公司确认原创/职务成果的版权归属、开源授权、贡献署名及品牌使用范围；
  包括自研定位包、桥接、摆腰、脚本和文档，不凭贡献者署名推定个人有权授权。
- [ ] 记录实际上游 fork/tag/commit，补齐缺失 LICENSE/NOTICE 和来源信息，
  包括 `matplotlibcpp.h`、Scancontext 内嵌代码及上述定位包；保留已有声明。
- [ ] 对照实际基线核实修改文件，按适用许可补充修改说明与日期；README 署名不能替代文件修改声明。
- [ ] 审核实际链接/派生关系和许可证兼容性，不仅凭 ROS 包边界或“放在不同目录”判断。
  分发 GPL 二进制时落实相匹配的对应源码、修改内容及构建/安装脚本等交付义务，
  不能把任意仓库链接视为已经满足要求。依据见上述 GPL v2 全文第 1-3、9 条。
- [ ] 核对随 Git 分发的 OpenCV/Livox 二进制快照的实际来源、版本、组件及
  LICENSE/NOTICE 材料，确认适用的再分发条件和源码交付范围。
  SDK 和 `agi/aimdk-dev:dev` 基底由使用者自行取得，本项目不直接分发它们或成品镜像。
- [ ] 审核将公开的 Git 历史、归档和配置中的凭证、内部资料及机器人标定数据。
  Git 历史中的 `deploy_deps/{g2o_libs,livox,livox_lib}.tar.gz`，以及当前跟踪的
  `deploy_deps/host_usr_local_opencv_livox.tar.gz`，不会因 `.gitignore` 而消失。
  公开前决定保留合规材料、经批准清理历史，或建立审核后的干净发布仓库。

审核通过前不将当前工作树标为“已完成开源合规”。上述待办是本项目的发布流程，
不对第三方已有开源许可证授予的权利增加限制。

GitHub 不一定会将这份混合许可说明自动识别为某一种标准许可证；不得为自动识别而把整个仓库统一标为 GPL、MIT 或 Apache-2.0。

## 2026-12-03 本地核查记录

以下为当日取证范围与结果；MiniZip 修复包、源码及校验材料见 [deploy_deps/minizip](deploy_deps/minizip/README.md)，回归入口为 `tests/security/test_minizip.py`。构建日志和镜像快照等过程证据保存在合规内部存档，不随仓库分发。2026-12-04 fetch 后已可解析报告冻结提交，文中无法解析的描述仅记录当时限制。

### 2026-12-03 已补回的交付材料

- 当前二进制归档 SHA-256 与历史许可说明指定的
  `598e9599b71788fb623cd56444b372592fee20c8d233c8c1514e08c873824237` 一致。
  已将历史材料原样恢复至 [deploy_deps/LICENSES.md](deploy_deps/LICENSES.md)
  和 [deploy_deps/licenses/](deploy_deps/licenses/)，共 51 个文件。
- 恢复时验证了 49 项 SHA256SUMS 及 44 条 UPSTREAM_FILES.json 的大小和哈希。
  这是历史材料完整性和目标归档的匹配验证，并非重新从上游下载验证，
  也不消除其中明确记载的精确构建来源未决项。
- `Dockerfile.slim` 现将说明及 licenses 目录复制到
  `/usr/local/share/licenses/aimdk-slam-deps/`，并验证 SHA256SUMS。
  已有镜像不会自动更新，须下次构建才包含这些文件。
- 三个源码包目前只有 package.xml 的许可标签，未找到可确认权利人的声明。
  未擅自给 MIT 许可添加公司版权，也未假设 Apache 标签覆盖内嵌第三方文件；
  此部分仍待权利人/来源确认，不能宣称缺失材料全部补齐。

### 2026-12-03 安全报告许可证告警复核（未关闭）

后续扩大核查：检索本地 41 个可达提交及其中 6 份唯一历史归档的
成员名和文件内容，未命中 OceanBase、Xtreme-Firmware、OTTO 的名称模式。
逐提交检索结果保存在合规内部存档，不随仓库分发。
名称搜索不能排除代码改名、静态编译或扫描范围差异。
问题 6、7、10 暂按报告保留风险，状态为“报告告警，实际组件身份待核实”，
不记为误报，也不记为已确认使用或整改完成。

历史对象中另发现 `deploy_deps/host_usr_local_opencv_livox.LICENSES.tar.gz`
（blob `98c0a8e7d96e87126c511e7250f28b9e71cfbe14`，归档许可材料），
含 OpenCV、Livox 及第三方许可证、来源清单和归档证据。
原样保留于合规内部存档（不随仓库分发）。
所以“缺失”应限定为当前交付目录未见配套材料，不能推断历史从未收集过。
该历史包尚未完成来源清单与当前交付二进制的匹配核对，不能直接作为合规完成证明。

报告 CA202612020008 的组件许可证告警 6–11 尚未完成整改。
报告仅列组件名称和许可证，未提供对应命中文件路径、版本与识别依据；
不能据组件名称直接补写许可、判定误报或宣布合规。
本次检查当前工作树及当前 `deploy_deps` 归档，不覆盖历史提交、外部镜像和扫描时的全部输入。

| 报告项 | 当前核查证据 | 状态及下一步 |
|---|---|---|
| 6 oceanbase / AGPL-3.0-or-later | 常规源码、依赖声明和当前归档中未找到组件名称证据 | 待取得扫描命中文件路径与指纹依据；未判定误报 |
| 7 Xtreme-Firmware / GPL-3.0-only | 同上 | 待核实实际组件身份与来源 |
| 8–9 cairo / LGPL-2.0-only、MPL-1.1 | 归档的 highgui 动态链接 cairo；容器包为 `1.16.0-5ubuntu2.1`，许可说明写 LGPL 2.1 或 MPL 1.1 | 报告的 LGPL 2.0 版本标识需复核；MPL 1.1 有依据，但不应忽略原文中的许可选择关系。交付整改未关闭 |
| 10 OTTO / MPL-2.0 | 常规源码、依赖声明和归档文件名未找到对应组件 | 待取得扫描命中文件与识别依据；未判定误报 |
| 11 launch / MPL-2.0 | 容器的 launch/package.xml 与 Debian copyright 都声明 Apache License 2.0 | 与报告不一致；已具备当前容器组件识别复核证据，仍需扫描命中路径以关闭报告项 |

已确认的材料缺口：

进一步证据（2026-12-03）：

- 本地 `readelf -d` 确认归档的 `libopencv_highgui.so` 有
  `NEEDED: libcairo.so.2`，因此 cairo 是该二进制的动态运行依赖，
  不再仅是字符串线索。仍需核对容器中实际 cairo 版本、许可文件及交付范围。
- ROS 官方 Humble 分支的 [launch/package.xml](https://github.com/ros2/launch/blob/humble/launch/package.xml)
  声明 `Apache License 2.0`，与扫描报告的 MPL-2.0 不一致。
  这支持组件识别需复核，但不能替代实际安装版本的证据，也不排除扫描输入中存在其他同名组件。
- 归档 SHA-256、许可文件名检查及 highgui 的动态依赖证据保存在合规内部存档，不随仓库分发。
- 容器原始许可文件随交付材料保存在
  [deploy_deps/licenses/](deploy_deps/licenses/)。
  `launch/package.xml` 写版本 `1.0.10`，但 dpkg 数据库写
  `1.0.14-1jammy.20260307.132907`，须保留这一差异，不能只按包数据库推定运行代码版本。
  两处许可证声明均为 Apache License 2.0。
- 已取得容器 Livox-SDK2 的完整 `LICENSE.txt`、spdlog LICENSE 和源码 revision。
  这补充了可核对材料，但尚未证明该源码就是归档二进制的构建来源。
- 本地无法解析报告冻结提交 `3612b8345bb1ae3b82cc7d5960cad946bc72b18e`，
  因而当前工作树/容器证据不能冒充该扫描快照的完整证据。
  当前未修改系统许可文件、未移除组件，也未将任何告警标记为已解决。

- `fastlio_pcd_localization`、`fastlio_bbs_localization` 声明 MIT，
  `fastlio_scancontext` 声明 Apache-2.0，但各目录无独立 LICENSE/NOTICE/COPYING。
  需先核对权利人和授权来源，再补充准确材料，不能虚构版权人。
- `deploy_deps/host_usr_local_opencv_livox.tar.gz` 共 453 个归档成员，
  未发现文件名含 LICENSE/NOTICE/COPYING 的许可材料。
  应核对二进制实际来源、版本、构建依赖及仓库外配套交付材料，再补齐。
- 当前归档检查不等于完整供应链审计；报告另外列出的 OpenCV/zlib CVE
  也不在本次 5 项源码输入校验修复的完成范围内。
