#!/bin/sh
# Inside-namespace setup: persistent buildenv + mount points + pivot_root.
#
# Started by 00-buildenv.sh as
#   [sg <group> -c] unshare -rmp --map-auto --fork /bin/sh ns-init.sh
#
# Required env: BUILDENV, STAGE3_FILE, STAGE3_DIR, PROJECT_ROOT, OUTPUT_ROOT,
# NS_LOG, FRESH (true: wipe and re-extract the buildenv), BINFMT_NAME,
# BINFMT_LINE (binfmt_misc entry for the target arch qemu).
# Signals readiness by creating /mnt/output/.ns-ready (seen on the host as
# _build/output/.ns-ready). Everything it prints goes to NS_LOG.
#
# Unlike a tmpfs buildenv, the buildenv directory persists on disk between
# namespaces (and reboots): the stage3 is extracted once, recorded in a
# marker file, and reused until FRESH=true or the stage3 archive changes.

set -eu
exec >"$NS_LOG" 2>&1 </dev/null

marker="$BUILDENV/.buildenv-stage3"
want=$(basename "$STAGE3_FILE")

if [ "$FRESH" = true ] || [ ! -f "$marker" ] || [ "$(cat "$marker")" != "$want" ]; then
    echo "Wiping buildenv..."
    find "$BUILDENV" -mindepth 1 -xdev -delete
    echo "Extracting stage3 $want..."
    tar xpf "$STAGE3_FILE" -C "$BUILDENV" \
        --xattrs-include="*.*" --numeric-owner --exclude="./dev"
    echo "$want" > "$marker"
else
    echo "Reusing buildenv ($want)"
fi

mkdir -p "$BUILDENV/mnt/project" "$BUILDENV/mnt/output" "$BUILDENV/mnt/stage3"
mkdir -p "$BUILDENV/proc" "$BUILDENV/sys" "$BUILDENV/dev" "$BUILDENV/run"
mkdir -p "$BUILDENV/tmp" "$BUILDENV/etc" "$BUILDENV/.pivot_old"
mkdir -p "$BUILDENV/target" "$BUILDENV/work"

# The buildenv is a plain directory: bind it onto itself so it is a mount
# point (pivot_root requires one).
mount --bind "$BUILDENV" "$BUILDENV"

mount --bind "$PROJECT_ROOT" "$BUILDENV/mnt/project"
mount -o remount,bind,ro "$BUILDENV/mnt/project"
mount --bind "$OUTPUT_ROOT" "$BUILDENV/mnt/output"
mount --bind "$STAGE3_DIR" "$BUILDENV/mnt/stage3"
mount -o remount,bind,ro "$BUILDENV/mnt/stage3"

mount -t proc proc "$BUILDENV/proc"
mount -t tmpfs -o mode=0755 tmpfs "$BUILDENV/dev"
for dev in null zero full random urandom tty; do
    touch "$BUILDENV/dev/$dev"
    mount --bind "/dev/$dev" "$BUILDENV/dev/$dev"
done
ln -s /proc/self/fd "$BUILDENV/dev/fd"
ln -s /proc/self/fd/0 "$BUILDENV/dev/stdin"
ln -s /proc/self/fd/1 "$BUILDENV/dev/stdout"
ln -s /proc/self/fd/2 "$BUILDENV/dev/stderr"
mkdir "$BUILDENV/dev/pts"
mount -t devpts -o newinstance,ptmxmode=0666 devpts "$BUILDENV/dev/pts"
ln -s pts/ptmx "$BUILDENV/dev/ptmx"
mkdir "$BUILDENV/dev/shm"
mount -t tmpfs -o mode=1777 tmpfs "$BUILDENV/dev/shm"
mount -t tmpfs -o mode=0755 tmpfs "$BUILDENV/run"
mount -t tmpfs -o mode=1777 tmpfs "$BUILDENV/tmp"

cat /etc/resolv.conf > "$BUILDENV/etc/resolv.conf" 2>/dev/null || true

cd "$BUILDENV"
pivot_root . .pivot_old
cd /

umount -l /.pivot_old
rmdir /.pivot_old

# binfmt_misc instance private to this user namespace (Linux 6.7+). The qemu
# interpreter is registered here when the buildenv already has it (it is
# built by step 01, which registers it the first time).
mount -t binfmt_misc binfmt_misc /proc/sys/fs/binfmt_misc
if [ -x "/usr/bin/$BINFMT_NAME" ] && [ ! -e "/proc/sys/fs/binfmt_misc/$BINFMT_NAME" ]; then
    printf '%s' "$BINFMT_LINE" > /proc/sys/fs/binfmt_misc/register
    echo "Registered $BINFMT_NAME in binfmt_misc"
fi

touch /mnt/output/.ns-ready
exec sleep infinity >/dev/null 2>&1
