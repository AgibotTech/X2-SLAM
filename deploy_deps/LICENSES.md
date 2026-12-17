# OpenCV/Livox 二进制快照的许可材料

核对日期：2026-11-19。对象：`host_usr_local_opencv_livox.tar.gz`，SHA-256 为 `598e9599b71788fb623cd56444b372592fee20c8d233c8c1514e08c873824237`。

本文件说明随这个资产补充的许可原文、版权声明和版本证据，不重新授权第三方代码，也不把整个快照统一标成 Apache-2.0。

## 已补充的材料

| 范围 | 原文位置 | 版本/适用范围证据 |
| --- | --- | --- |
| OpenCV 主许可与版权 | `licenses/opencv-4.8.0/LICENSE`、`COPYRIGHT`、`doc/LICENSE_CHANGE_NOTICE.txt` | Apache-2.0 主许可；保留历史 BSD 说明及原权利人声明。二进制显示 OpenCV 4.8.0，但实际构建标识是 `4.8.0-1-g6371ee1` |
| OpenCV 已有文件级 BSD 声明 | `licenses/archive-evidence/OpenCV-legacy-BSD-from-archived-header.txt` | 从本归档头文件原样提取，不用包级 Apache 元数据覆盖文件级声明 |
| Livox-SDK2 | `licenses/livox-sdk2-v1.3.1/LICENSE.txt`；`licenses/archive-evidence/Livox-MIT-from-archived-header.txt` | 包内三个 Livox 头文件与官方 v1.3.1 完全一致，包含原始 2022 Livox MIT 声明；这证明头文件来源，不独立证明共享库的精确构建 revision |
| Livox 内嵌第三方 | `licenses/livox-sdk2-v1.3.1/3rdparty/` | 保留 FastCRC、RapidJSON、spdlog、fmt 的原始许可；上游 SDK 总声明也一并保留 |
| OpenCV DNN 依赖 | `licenses/opencv-4.8.0/3rdparty/protobuf/LICENSE`、`3rdparty/flatbuffers/LICENSE.txt`、`inline-notices/Caffe-BSD-from-proto.txt`、`modules/dnn/src/torch/COPYRIGHT.txt` | 编译信息显示 Protobuf 3.19.1、Flatbuffers 23.5.9；保留源码树中的模型解析相关声明 |
| OpenCV 媒体/数值依赖 | `licenses/opencv-4.8.0/3rdparty/` | 已复制参考源码中的 libwebp、OpenJPEG、zlib、libpng、libjpeg-turbo、libtiff 等原始法律文件。编译信息区分内建 WebP/OpenJPEG 与系统动态库，不能把参考材料的存在等同于这些组件全部随包分发 |
| Carotene / ITT | `licenses/opencv-4.8.0/inline-notices/Carotene-*`、`3rdparty/ittnotify/src/ittnotify/` | 编译信息显示 Carotene 与 Intel ITT。Carotene 原版权/BSD 条款从参考源码提取；ITT 原 BSD 和 GPL 可选文本都保留，不能因此推定同时适用两种许可 |
| G-API 的 ADE | `licenses/ade-v0.1.2a/LICENSE` | 参考 OpenCV 4.8.0 的 `DownloadADE.cmake` 固定 v0.1.2a，保留其 Apache-2.0 原文；实际构建未记录完整 ADE revision |
| Eigen | `licenses/eigen-3.4.0/COPYING.*` | 编译信息显示 Eigen 3.4.0。原 `COPYING.README` 说明主要为 MPL-2.0，部分文件有 BSD/LGPL 条款；完整保留原文本，不擅自将全部文件归为 MPL-2.0 |
| FLANN | `licenses/archive-evidence/FLANN-BSD-from-archived-header.txt` | 直接从归档内头文件提取 Muja/Lowe 的原始 BSD 版权、条件和免责声明 |

上游参考源码树中的其他 LICENSE/COPYING/COPYRIGHT 等文本也予以保留，以免遗漏已有材料。**收录某份许可不表示该组件一定编入了快照，也不表示该许可适用于整个归档。** 例如 RapidJSON 总声明中的 JSON-checker 条款是特定上游目录的条款，不能推定它适用于 SDK 的所有 JSON 处理代码。

## 来源与可复核性

`licenses/UPSTREAM_FILES.json` 逐文件记录来源 URL、固定 revision、大小和 SHA-256。许可原文不改写。

- OpenCV 4.8.0 参考 release：`f9a59f2592993d3dcc080e495f4f5e02dd8ec7ef`，https://github.com/opencv/opencv/tree/f9a59f2592993d3dcc080e495f4f5e02dd8ec7ef
- Livox-SDK2 v1.3.1：`f5d9375f84efe2b15bc0a052d3e18482ed13adf4`，https://github.com/Livox-SDK/Livox-SDK2/tree/f5d9375f84efe2b15bc0a052d3e18482ed13adf4
- ADE v0.1.2a：`7f3635095cb19a49aafc777f22ad0d73eb65cb93`，https://github.com/opencv/ade/tree/7f3635095cb19a49aafc777f22ad0d73eb65cb93
- Eigen 3.4.0 公开镜像：`3147391d946bb4b6c68edd901f2add6ac1f31f8c`，https://github.com/eigen-mirror/eigen/tree/3147391d946bb4b6c68edd901f2add6ac1f31f8c

`licenses/archive-evidence/OpenCV-build-information.txt` 保留二进制实际嵌入的构建信息；其他 archive-evidence 文件是从已有头文件提取的原始声明。

## 随交付保留

- 下载、镜像复制或再分发该二进制快照时，将本文件、`licenses/`（或其完整压缩副本）和校验文件一并交付，不能只提供一个归档 URL 而丢掉声明。
- 若对外分发成品容器，应把相关许可/声明放进镜像的可读位置，并另行核对基础镜像及运行时依赖；原 Dockerfile 只复制二进制归档，不会自动复制这些新增 sidecar 文件。
- 对修改过的源文件及对应构建，应按适用许可保留修改说明。版权人姓名和许可证原文不替换成项目维护者或组织名称。

## 尚不能由“补许可文件”解决的事项

1. OpenCV 二进制实际标识为 `4.8.0-1-g6371ee1`，不是纯 4.8.0 release。本次未在官方仓库定位到该短 revision，故上述原文以 4.8.0 release 作为参考，不能冒称精确 fork/完整对应源码已经核实。需要原构建者补充那一次修改、源码和构建记录。
2. Livox 头文件已精确匹配 v1.3.1；共享库的完整构建来源/本地修改仍须由原构建者确认。
3. 归档中的 OpenCV videoio/highgui/gapi 动态依赖外部 FFmpeg、GStreamer、GTK/glib、TBB、JPEG/PNG/TIFF 等库。它们没有直接作为独立文件装入此快照；实际目标镜像中这些库的配置和许可（特别是 FFmpeg 的 GPL/LGPL 选项）、链接兼容性和必要源码材料仍需按实际环境核对。
4. 提供 GPL/LGPL/MPL 等许可原文，或给出任意参考源码链接，不等于对应源码、重新链接及其他适用义务已经履行。

**本次补充了可确认的原始许可与版权材料；不将整个快照或 SLAM 项目标记为“完整发布审核已通过”。**
