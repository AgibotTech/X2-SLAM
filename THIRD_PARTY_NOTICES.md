# Third-party notices

**English** | [简体中文](THIRD_PARTY_NOTICES-cn.md)

Original code and documentation in this repository are licensed under the Mulan PSL v2 in the root [LICENSE](LICENSE).
Copyright ownership and the external authorization scope must still be confirmed by the company; see the
pre-publication checklist in [LICENSES.md](LICENSES.md#pre-publication-checklist).
This file lists third-party code shipped with the repository, binary snapshots kept in Git, and external dependencies fetched at build time.

**This file does not change any third-party license and does not replace the LICENSE/NOTICE texts kept in each component directory.**
The full license audit, open items, and known gaps are recorded in [LICENSES.md](LICENSES.md).

## 1. Third-party source shipped with the repository

| Component | Location | License | Upstream |
| --- | --- | --- | --- |
| FAST-LIO / FAST-LIO2 (Livox derivative) | `src/fast_lio/` | GPL-2.0 (declared in `package.xml` and the bundled LICENSE); LOAM-derived files keep BSD-3-Clause headers | <https://github.com/hku-mars/FAST_LIO> |
| ikd-Tree | `src/fast_lio/include/ikd-Tree/` | GPL-2.0 | <https://github.com/hku-mars/ikd-Tree> |
| IKFoM toolkit | `src/fast_lio/include/IKFoM_toolkit/` | BSD-3-Clause (file headers keep the University of Hong Kong copyright) | <https://github.com/hku-mars/IKFoM> |
| matplotlibcpp | `src/fast_lio/include/matplotlibcpp.h` | No license statement in the file; upstream license to verify | <https://github.com/lava/matplotlib-cpp> |
| 3D-BBS | `src/3d_bbs/` | MIT (Copyright (c) 2023 KokiAoki) | <https://github.com/KOKIAOKI/3d_bbs> |
| Scan Context (E1R adaptation) | `src/fastlio_scancontext/include/scancontext/Scancontext.{h,cpp}` | Derived from gisbi-kim/scancontext; upstream license to verify, `package.xml` declares Apache-2.0 | <https://github.com/gisbi-kim/scancontext> |
| nanoflann | `src/fastlio_scancontext/include/scancontext/nanoflann.hpp` | BSD-3-Clause (Muja, Lowe, Blanco) | <https://github.com/jlblancoc/nanoflann> |
| KDTreeVectorOfVectorsAdaptor | `src/fastlio_scancontext/include/scancontext/KDTreeVectorOfVectorsAdaptor.h` | BSD-3-Clause (Jose Luis Blanco) | <https://github.com/jlblancoc/nanoflann> |
| rtabmap_sync / stereo_sync (modified source) | `patches/rtabmap_sync/` | BSD-3-Clause (IntRoLab / Université de Sherbrooke) | <https://github.com/introlab/rtabmap_ros> |
| RTAB-Map ICP patches | `patches/rtabmap/*.patch` | Modifications of BSD-3-Clause code, under the original RTAB-Map license | <https://github.com/introlab/rtabmap> |

The original packages `src/fastlio_pcd_localization/`, `src/fastlio_bbs_localization/`, and the Scan Context backend
under `src/fastlio_scancontext/` have no standalone LICENSE file yet, and their `package.xml` license fields are not
confirmed by the rights holder. See the "Current declarations" table in [LICENSES.md](LICENSES.md#current-declarations).

## 2. Dependency snapshots kept in Git

| Component | Location | License | Upstream |
| --- | --- | --- | --- |
| OpenCV 4.8.0 (ARM64 headers and binaries) | `deploy_deps/host_usr_local_opencv_livox.tar.gz` | Apache-2.0, with legacy BSD notices on some files | <https://github.com/opencv/opencv> |
| Livox-SDK2 v1.3.1 (headers and shared library) | same archive | MIT, embedding FastCRC / RapidJSON / spdlog / fmt | <https://github.com/Livox-SDK/Livox-SDK2> |
| Eigen 3.4.0 | `deploy_deps/licenses/eigen-3.4.0/` | Mostly MPL-2.0, some files also BSD/LGPL | <https://gitlab.com/libeigen/eigen> |
| ADE v0.1.2a | `deploy_deps/licenses/ade-v0.1.2a/` | Apache-2.0 | <https://github.com/opencv/ade> |
| FLANN | `deploy_deps/licenses/archive-evidence/` | BSD-3-Clause | <https://github.com/flann-lib/flann> |
| MiniZip (CVE-2023-45853 backport) | `deploy_deps/minizip/` | zlib license, Debian `minizip` packaging | <https://github.com/madler/zlib> |

Per-file source commits and SHA-256 values are in [deploy_deps/LICENSES.md](deploy_deps/LICENSES.md) and
[deploy_deps/licenses/UPSTREAM_FILES.json](deploy_deps/licenses/UPSTREAM_FILES.json).
The license materials of these snapshots are installed into `/usr/local/share/licenses/aimdk-slam-deps/` in the built image.

## 3. Dependencies fetched at build time (not shipped)

`container/build.sh` shallow-clones the following pinned tags into `third_party/`; users obtain them separately and
follow the license of the version actually installed:

| Component | Pinned version | License | Upstream |
| --- | --- | --- | --- |
| Livox-SDK2 | `v1.3.1` | MIT | <https://github.com/Livox-SDK/Livox-SDK2> |
| livox_ros_driver2 | `1.2.6` | MIT | <https://github.com/Livox-SDK/livox_ros_driver2> |
| RTAB-Map | `0.23.7` | BSD-3-Clause | <https://github.com/introlab/rtabmap> |
| rtabmap_ros | `0.23.7-humble` | BSD-3-Clause | <https://github.com/introlab/rtabmap_ros> |
| vision_opencv (cv_bridge, image_geometry) | `3.2.1` | Apache-2.0 (some files BSD) | <https://github.com/ros-perception/vision_opencv> |
| GTSAM (needed by `fastlio_scancontext` only) | from the system | BSD-3-Clause | <https://github.com/borglab/gtsam> |

## 4. Runtime environment

ROS 2 Humble, CUDA, NVIDIA drivers and CDI, Ubuntu system libraries, the AimDK SDK, and the `agi/aimdk-dev:dev`
base image are obtained by the user from their official channels and follow their own terms. This repository does not
relicense or redistribute them.

## 5. Modification notes

Where upstream code was changed, and under which terms:

- FAST-LIO and related files: original copyright headers remain in `src/fast_lio/`; newly written files (TF bridge, grid saver, PCD exporter, and similar) are original contributions whose rights holder, authorization scope, and inclusion under the root LICENSE still need company confirmation
- RTAB-Map changes: [patches/rtabmap/README.md](patches/rtabmap/README.md)
- rtabmap_sync changes: [patches/rtabmap_sync/README.md](patches/rtabmap_sync/README.md)

Distributing binaries that contain GPL-2.0 code requires the corresponding source and build scripts under GPL v2
Sections 1-3 and 9. The links in this file do not by themselves satisfy that obligation; see the
pre-publication checklist in [LICENSES.md](LICENSES.md#pre-publication-checklist).
