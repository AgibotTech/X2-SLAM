#!/bin/bash
set -euo pipefail
cd /work
sha256sum -c sources.SHA256SUMS
dpkg-source -x minizip_1.1-8build1.dsc source
cd source
sed 's@contrib/minizip/@@g' ../73331a6a0481067628f065ffe87bb1d8f787d10c.patch > debian/patches/CVE-2023-45853.patch
printf '\nCVE-2023-45853.patch\n' >> debian/patches/series
{ cat <<'EOF'
minizip (1.1-8build1+aimdk1) jammy; urgency=medium

  * Backport upstream 73331a6: reject ZIP header fields over 65535 bytes.
  * Local AIMDK rebuild for CVE-2023-45853; preserve upstream ABI.

 -- AIMDK local build <noreply@localhost>  Thu, 03 Dec 2026 16:00:00 +0800

EOF
cat debian/changelog; } > debian/changelog.new
mv debian/changelog.new debian/changelog
dpkg-buildpackage -b -us -uc -j2
cd /work
# Ship the patched quilt source tree, not the build directory. Exclude packaging
# by-products and debug symbols (debian/.debhelper/*/dbgsym-root), generated
# autotools output, objects and logs. The orig tarball itself is not modified.
tar --sort=name --mtime='2026-12-03 16:00:00+0800' --owner=0 --group=0 --numeric-owner \
    --exclude='./debian/.debhelper' --exclude='./debian/files' \
    --exclude='./debian/*.substvars' --exclude='./debian/*.debhelper.log' \
    --exclude='./debian/autoreconf.*' --exclude='./debian/libminizip1' \
    --exclude='./debian/libminizip-dev' --exclude='./debian/minizip' \
    --exclude='*.o' --exclude='*.lo' --exclude='.libs' \
    --exclude='Makefile' --exclude='autom4te.cache' \
    -cf - source | gzip -9n > minizip-1.1-8build1+aimdk1-source.tar.gz
sha256sum ./*.deb ./*source.tar.gz > packages.SHA256SUMS
