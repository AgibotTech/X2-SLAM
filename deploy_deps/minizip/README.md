# MiniZip CVE-2023-45853 本地回补

基线为 Ubuntu `minizip 1.1-8build1` 源包；修复来自 zlib 官方提交
`73331a6a0481067628f065ffe87bb1d8f787d10c`。本地包版本为
`1.1-8build1+aimdk1`，不是 Ubuntu 官方发布版本。

`sources.SHA256SUMS` 固定输入，原 `.dsc` 另含两个源码归档的官方 SHA-256。
通过 HTTPS 获取材料，未独立完成发布者 GPG 身份验证。

在 ARM64 Ubuntu 22.04 的隔离构建容器中，将本目录挂载为 `/work`，
安装 `debhelper dh-autoreconf zlib1g-dev` 后执行 `bash /work/build.sh`。
脚本校验源码、通过 Debian quilt 回补官方长度校验、保留原打包规则，
生成 `.deb`、已打补丁的源码树归档和 `packages.SHA256SUMS`。源码归档只含 quilt 源树，不含构建目录、调试符号和打包残留。

镜像使用 `tools/podman_container/Dockerfile.minizip-fixed`：构建上下文需包含
上述产物以及 `deploy_deps/LICENSES.md`、`deploy_deps/licenses/`，
通过 `--build-arg BASE_IMAGE=<已核实的本地完整镜像ID>` 固定基础镜像，
使用 `--pull=never --network=none` 构建独立新标签。
原镜像标签不会自动更新。修复包也应保留供后续完整重建安装；
只使用原 Dockerfile.slim 不能保证获得此回补。

回归入口：`python3 tests/security/test_minizip.py`，在目标镜像中执行。
检查四类字段的 65535/65536 字节边界、正常 STORE/DEFLATE 写入及 MiniZip 解压。
只分配约 64 KiB 的边界数据，不构造整数溢出。

回归入口：`python3 tests/security/test_minizip.py`。构建日志和镜像快照保存在合规内部存档，不随仓库分发。

仓库已保留本次 ARM64 构建产物于 `artifacts/`。可用
`tools/podman_container/build_minizip_fixed.sh <base-image-id> <new-tag>`
直接校验产物并组装临时构建上下文，无需再次从网络安装打包依赖。
源码树归档采用 Debian quilt 布局，修复位于 `debian/patches/CVE-2023-45853.patch`；
原始 `.orig.tar.xz` 和 Ubuntu 补丁未改动，归档内容为 1.1 源码加全部补丁后的结果。
