# Licenses and Release Check

**English** | [简体中文](LICENSES-cn.md)

This project is planned for public release as the AgiBot X2 SLAM solution, and **the release review is not yet complete**.
This file is the license inventory and review record; it is not a unified license for the whole repository or image, and it does not change the existing upstream licenses.
Contribution credit is not copyright ownership; the rights holder and external authorization scope of the original code must be confirmed by the company.

The root [LICENSE](LICENSE) contains the Mulan PSL v2 text, intended **only for original AgiBot code and documentation**, subject to confirmation of rights and authorization. FAST-LIO, RTAB-Map,
3D-BBS, Scan Context, Livox, OpenCV, and other third-party parts keep their own licenses; see
[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md). The root LICENSE does not resolve the open items below and does not
relicense third-party code.

## Current declarations

| Scope | Verifiable declaration | Text or declaration location | Open items |
|---|---|---|---|
| `src/fast_lio/` | GPL v2 full text; the package field in the initial commit `b06aa48` is `GPL-2.0` | [License text](src/fast_lio/LICENSE), [package field](src/fast_lio/package.xml) | Exact upstream revision and the `only` / `or-later` choice are not yet verified |
| `src/fast_lio/include/ikd-Tree/` | GPL v2 full text | [License text](src/fast_lio/include/ikd-Tree/LICENSE) | Actual upstream revision and version option to verify |
| LOAM / IKFoM files embedded in FAST-LIO | Some files keep a BSD-3-Clause declaration | File headers, e.g. [`laserMapping.cpp`](src/fast_lio/src/laserMapping.cpp) and related headers | Keep the independent declarations; do not rewrite every file to GPL |
| `src/3d_bbs/` | MIT | [License text](src/3d_bbs/LICENSE) | Keep the text and copyright; verify embedded third-party content separately |
| `patches/rtabmap_sync/` | File-level BSD-3-Clause declaration | File headers of `stereo_sync.cpp` and `stereo_sync.hpp` | Keep the original author, license, and disclaimer; handle modification notes under the applicable terms |
| `src/fastlio_pcd_localization/`, `src/fastlio_bbs_localization/` | `package.xml` declares MIT; no standalone LICENSE in the directory | [PCD package field](src/fastlio_pcd_localization/package.xml), [BBS package field](src/fastlio_bbs_localization/package.xml) | Source, copyright, and authorization scope to verify; do not substitute another component's MIT text |
| `src/fastlio_scancontext/` | `package.xml` declares Apache-2.0; no standalone LICENSE in the directory | [Package field](src/fastlio_scancontext/package.xml); embedded files such as `nanoflann.hpp` keep their own third-party declarations | Complete the source and license materials; do not rewrite embedded content to Apache-2.0 |
| External RTAB-Map, Livox, OpenCV, etc. | Governed by the LICENSE/NOTICE of the version actually used | Kept with the corresponding delivery | Do not replace them with this repository's metadata |

License names here are existing records; they do not mean that every source, authorization scope, or compatibility question is resolved.
Usage examples at the end of the GPL full text cannot replace the rights holder's version choice for specific code; this review does not add `or-later` or upgrade the license on its own.

### fast_lio metadata correction

On 2026-09-22 the `BSD` field in `src/fast_lio/package.xml` was restored to the historical `GPL-2.0`,
based on the local GPL v2 license text and the initial commit record. This corrects the package-level description; it is not a relicensing,
and it does not cancel the original license of the BSD files inside.

The current flat import history is not enough to determine the complete upstream fork/commit or the `only` / `or-later` option.
The historical `GPL-2.0` notation is kept for now; before publication, determine the exact identifier from the actual source, and do not add `or-later` or upgrade GPL on your own.
Usage examples at the end of the GPL full text cannot replace the rights holder's version choice for this code.

## Binary snapshots and external dependencies

| Content | Delivery scope and handling |
|---|---|
| `deploy_deps/host_usr_local_opencv_livox.tar.gz` | OpenCV/Livox headers and binary snapshot kept with Git; it does not contain the corresponding dependency sources. The actual components, versions, licenses, NOTICE, and applicable source delivery scope still need review; the SHA256 check does not prove redistribution authorization |
| External Livox, RTAB-Map, vision_opencv, and similar sources | Obtained separately by the user following the dependency steps in the README; governed by the actual versions and their embedded dependencies |
| SDK, container base, ROS, and GPU/system environment | Each follows its own terms under the actual acquisition method and final delivery; this file does not relicense them |

No ready-made image is provided for now. If an image, installed environment, or build artifacts are delivered later, verify the components actually contained in it separately; the source-repository notes cannot stand in for complete binary delivery materials.

## Pre-publication checklist

- [ ] Have the company confirm the copyright ownership, open-source authorization, contribution credit, and brand usage scope of the original / work-for-hire output;
  this covers the original localization packages, bridges, waist-scan, scripts, and documentation, and contribution credit does not by itself imply the individual may authorize.
- [ ] Record the actual upstream fork/tag/commit, and complete the missing LICENSE/NOTICE and source information,
  including `matplotlibcpp.h`, the embedded Scancontext code, and the localization packages above; keep the existing declarations.
- [ ] Verify the modified files against the actual baseline, and add modification notes and dates under the applicable license; a README credit cannot replace file-level modification statements.
- [ ] Review the actual linking / derivative relationships and license compatibility, not just the ROS package boundary or "kept in separate directories".
  When distributing GPL-covered binaries, satisfy the matching corresponding source, modification content, and build/install scripts;
  an arbitrary repository link does not satisfy this. See Sections 1-3 and 9 of the GPL v2 text above.
- [ ] Check the actual source, version, components, and LICENSE/NOTICE materials of the OpenCV/Livox binary snapshot distributed with Git,
  and confirm the applicable redistribution conditions and source delivery scope.
  The SDK and the `agi/aimdk-dev:dev` base are obtained by the user; this project does not distribute them or a ready-made image.
- [ ] Review the credentials, internal material, and robot calibration data in the Git history, archives, and configuration to be published.
  The historical `deploy_deps/{g2o_libs,livox,livox_lib}.tar.gz` and the currently tracked
  `deploy_deps/host_usr_local_opencv_livox.tar.gz` will not disappear because of `.gitignore`.
  Before publication, decide whether to keep compliant materials, clean the history with approval, or build a reviewed clean release repository.

Do not mark the current working tree as "open-source compliant" before the review passes. The items above are this project's release process
and do not add restrictions to the rights already granted by third-party open-source licenses.

GitHub may not automatically recognize this mixed-license description as any single standard license; do not label the whole repository as GPL, MIT, or Apache-2.0 just to obtain automatic recognition.

## Local verification and MiniZip rebuild

The December 3 evidence and its scope are recorded in the [Chinese verification notes](LICENSES-cn.md). The MiniZip repair packages, sources and checksums are shipped in [deploy_deps/minizip](deploy_deps/minizip/README.md), with regression coverage in `tests/security/test_minizip.py`; build logs and image snapshots are kept in the internal compliance archive and are not distributed with the repository. These records do not constitute complete release approval.
