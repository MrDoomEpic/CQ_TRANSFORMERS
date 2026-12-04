#!/bin/sh
# Step 01: configure the buildenv portage, sync the gentoo tree, install
# the host tools and the static qemu-user for the target arch.
#
# The buildenv stays on the stage3 default amd64 profile so most host tools
# come prebuilt from the official binhost. The gentoo tree synced here is
# shared read-only with the target chroot (step 02), so one sync serves
# both. Finally qemu is registered in the namespace-private binfmt_misc
# (ns-init.sh re-registers it whenever the namespace starts).
#
# Idempotent: emerge --noreplace, and the sync is a no-op when current.

set -eu
. "${SCRIPT_DIR}/lib.sh"

phase "Copying portage configuration"
ns_sh "$(cat <<'EOS'
# Keep the stage3 binrepos.conf (official binhost for this profile).
rsync -a --no-A --chmod=D755,F644 "$PROJECT/config/build/portage/" /etc/portage/
n=$(nproc)
printf '\nMAKEOPTS="-j%s -l%s"\n' "$n" "$n" >> /etc/portage/make.conf
mkdir -p /var/cache/distfiles "$TARGET" "$WORK"
EOS
)"

phase "Fetching the portage tree snapshot (webrsync)"
ns_sh 'emerge --sync'

# Separately and from source: with the binary virtual/zlib in the same
# resolution, portage tries to swap zlib for zlib-ng and gives up.
phase "Rebuilding zlib with static libraries (for static qemu)"
ns_sh 'emerge --oneshot --update --changed-use --quiet --usepkg-exclude "sys-libs/zlib virtual/zlib" sys-libs/zlib virtual/zlib'

phase "Installing host tools"
ns_sh 'emerge --noreplace --verbose app-emulation/qemu sys-fs/squashfs-tools sys-fs/dosfstools sys-fs/mtools sys-fs/e2fsprogs app-arch/cpio app-arch/zstd'

phase "Registering $QEMU in binfmt_misc"
ns_sh "$(cat <<'EOS'
qemu=/usr/bin/$1
file "$qemu" | grep -q "statically linked" || {
    echo "$qemu is not static: binfmt F would fail inside the chroot" >&2
    exit 1
}
[ -e "/proc/sys/fs/binfmt_misc/$1" ] || printf '%s' "$2" > /proc/sys/fs/binfmt_misc/register
sed 's/^/  /' "/proc/sys/fs/binfmt_misc/$1"
EOS
)" "$QEMU" "$BINFMT_LINE"
