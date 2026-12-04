# Target build chroot mount helpers. Sourced (POSIX sh, set -eu) by script
# bodies running in the buildenv; expects $CHROOT, $TARGET and $PROJECT bound
# by the snippet prelude (see lib.sh).
#
# The chroot is a target-arch stage3 under $CHROOT, executed through the
# qemu-user binfmt_misc entry registered in the namespace. It shares the
# buildenv gentoo repo and distfiles, sees the project read-only at
# /mnt/project, and the target rootfs at /target.
#
# Never delete anything under $CHROOT without chroot_umount first: the binds
# reach the gentoo repo, the distfiles and the target rootfs.

chroot_bind() {
    # chroot_bind <source> <path inside chroot> [ro]
    mkdir -p "$CHROOT$2"
    if ! mountpoint -q "$CHROOT$2"; then
        mount --bind "$1" "$CHROOT$2"
        if [ "${3:-}" = ro ]; then
            mount -o remount,bind,ro "$CHROOT$2"
        fi
    fi
}

chroot_mount() {
    [ -x "$CHROOT/bin/sh" ] || { echo "chroot not found at $CHROOT: run step 02 (make chroot)" >&2; return 1; }
    mkdir -p "$CHROOT/proc" "$CHROOT/dev" "$CHROOT/run" "$TARGET" /var/cache/distfiles
    mountpoint -q "$CHROOT/proc" || mount -t proc proc "$CHROOT/proc"
    mountpoint -q "$CHROOT/dev" || mount --rbind /dev "$CHROOT/dev"
    mountpoint -q "$CHROOT/run" || mount -t tmpfs -o mode=0755 tmpfs "$CHROOT/run"
    mkdir -p "$CHROOT/run/lock"
    chroot_bind /var/db/repos/gentoo /var/db/repos/gentoo ro
    chroot_bind /var/cache/distfiles /var/cache/distfiles
    chroot_bind /mnt/project /mnt/project ro
    chroot_bind "$TARGET" /target
    cat /etc/resolv.conf > "$CHROOT/etc/resolv.conf"
}

chroot_mounts() {
    # Mount points under $CHROOT, deepest first. /proc/mounts escapes
    # spaces; none are expected here.
    awk -v root="$CHROOT/" 'index($2, root) == 1 { print $2 }' /proc/mounts | sort -r
}

chroot_umount() {
    [ -d "$CHROOT" ] || return 0
    chroot_mounts | while read -r mnt; do umount -l "$mnt"; done
    if [ -n "$(chroot_mounts)" ]; then
        echo "still mounted under $CHROOT, refusing to continue:" >&2
        chroot_mounts >&2
        return 1
    fi
}

chroot_portage_config() {
    # Install config/build/target/portage into the chroot. Keeps the stage3
    # binrepos.conf (official binhost) and make.profile, which the project
    # config does not carry. Cheap, so every target-side step refreshes it.
    rsync -a --no-A --chmod=D755,F644 \
        "$PROJECT/config/build/target/portage/" "$CHROOT/etc/portage/"
    # savedconfig looks up <pkg>-<version> before <pkg>, and every build
    # saves a versioned copy: drop those so the project file is used.
    for f in "$PROJECT"/config/build/target/portage/savedconfig/*/*; do
        [ -f "$f" ] || continue
        rel=${f#"$PROJECT/config/build/target/portage/"}
        rm -f "$CHROOT/etc/portage/$rel"-[0-9]*
    done
    n=$(nproc)
    printf '\nMAKEOPTS="-j%s -l%s"\n' "$n" "$n" >> "$CHROOT/etc/portage/make.conf"
    # Local binpkg signing key (created by step 02, see chroot_signing_key).
    fpr_file=$CHROOT/root/.gnupg/binpkg-signing.fpr
    if [ -s "$fpr_file" ]; then
        printf 'FEATURES="${FEATURES} binpkg-signing"\nBINPKG_GPG_SIGNING_GPG_HOME="/root/.gnupg"\nBINPKG_GPG_SIGNING_KEY="0x%s"\n' \
            "$(cat "$fpr_file")" >> "$CHROOT/etc/portage/make.conf"
    fi
}
