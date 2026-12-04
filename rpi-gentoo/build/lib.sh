# Shared helpers, sourced by every step script (POSIX sh).
#
# Environment from build.sh: SCRIPT_DIR PROJECT_ROOT BUILD_ROOT NS_DIR ARCH
# CLEAN PACKAGES STEP.
#
# ns_sh <script> [args...]      run a POSIX sh snippet in the build namespace
# chroot_sh <script> [args...]  run a bash snippet inside the target chroot
#
# Both prepend a prelude binding these as plain, unexported shell variables
# (so generic names such as TARGET_ARCH, a GNU make built-in, never reach
# package builds started from the snippet):
#
#   TARGET_ARCH  <arch>
#   TARGET       /target/<arch>        target rootfs (chroot: /target)
#   WORK         /work/<arch>          step intermediates      (not in chroot)
#   CHROOT       /work/<arch>/chroot   target-arch build chroot (not in chroot)
#   OUTPUT       /mnt/output/<arch>    deliverables, = _build/output/<arch>
#                                                              (not in chroot)
#   PROJECT      /mnt/project          project tree, read-only
#   CLEAN        true|false
#   PACKAGES     target package set (config/build/packages/world.<arch>.txt)
#
# Anything else reaches a snippet as a positional argument ($1, ...), never
# spliced into its text. Snippets are passed as quoted heredocs so they can
# use any quoting.

# ---- per-arch facts (only arm64, the Raspberry Pi 5, is populated) ----

case "$ARCH" in
    arm64)
        # qemu-user for the chroot; binfmt magic/mask from qemu
        # scripts/qemu-binfmt-conf.sh. F: interpreter opened at registration
        # (works inside chroots without it), P: preserve argv[0] (busybox).
        QEMU=qemu-aarch64
        BINFMT_LINE=':qemu-aarch64:M::\x7fELF\x02\x01\x01\x00\x00\x00\x00\x00\x00\x00\x00\x00\x02\x00\xb7\x00:\xff\xff\xff\xff\xff\xff\xff\x00\xff\xff\xff\xff\xff\xff\xff\xff\xfe\xff\xff\xff:/usr/bin/qemu-aarch64:FP'
        CHROOT_STAGE3_URL=https://distfiles.gentoo.org/releases/arm64/autobuilds
        CHROOT_STAGE3_VARIANT=stage3-arm64-openrc
        # Kernel module flavour of kernel_2712.img (Raspberry Pi 5)
        KERNEL_FLAVOUR=-v8-16k+
        ;;
    *)
        echo "Error: unsupported ARCH=$ARCH" >&2
        exit 1
        ;;
esac

# The buildenv is always amd64: it is the build host userspace.
BUILDENV_STAGE3_URL=https://distfiles.gentoo.org/releases/amd64/autobuilds
BUILDENV_STAGE3_VARIANT=stage3-amd64-openrc

# ---- output ----

phase() {
    printf '\n==> %s: %s\n' "${STEP:-build}" "$*"
}

# ---- running snippets ----

ns_prelude() {
    printf 'set -eu\nTARGET_ARCH=%s\nTARGET=/target/%s\nWORK=/work/%s\nCHROOT=/work/%s/chroot\nOUTPUT=/mnt/output/%s\nPROJECT=/mnt/project\nCLEAN=%s\nPACKAGES="%s"\n' \
        "$ARCH" "$ARCH" "$ARCH" "$ARCH" "$ARCH" "$CLEAN" "$PACKAGES"
}

chroot_prelude() {
    printf 'set -eu\nTARGET_ARCH=%s\nTARGET=/target\nPROJECT=/mnt/project\nCLEAN=%s\nPACKAGES="%s"\n' \
        "$ARCH" "$CLEAN" "$PACKAGES"
}

ns_sh() {
    _script=$1
    shift
    sh "${SCRIPT_DIR}/ns-run.sh" /bin/sh -c "$(ns_prelude)
$_script" sh "$@"
}

# The outer snippet mounts what the chroot needs (build/chroot.sh), then
# replaces itself with the chroot bash: a login shell (the chroot profile
# sets PATH and the portage environment) with a clean environment.
chroot_sh() {
    _script=$1
    shift
    ns_sh "$(cat <<'OUTER'
. "$PROJECT/build/chroot.sh"
chroot_mount
exec chroot "$CHROOT" /usr/bin/env -i TERM="${TERM:-linux}" HOME=/root LANG=C.UTF-8 \
    /bin/bash -l -c "$@"
OUTER
)" "$(chroot_prelude)
$_script" bash "$@"
}

# ---- stage3 (host side) ----

# fetch_stage3 <autobuilds url> <variant>
# Download the latest stage3 into _build/stage3 and verify it: GPG signature
# of the release manifest and of the checksum file (Gentoo release keys
# located via WKD), then sha256. Prints the archive file name on stdout.
fetch_stage3() {
    _url=$1 _variant=$2 _dir=${BUILD_ROOT}/stage3
    mkdir -p "$_dir/gpg"
    chmod 0700 "$_dir/gpg"
    (
        export GNUPGHOME="$_dir/gpg"
        cd "$_dir"
        gpg --quiet --auto-key-locate=clear,nodefault,wkd --locate-key releng@gentoo.org >/dev/null 2>&1

        echo "Fetching the latest $_variant manifest..." >&2
        curl -fsSL "${_url}/latest-${_variant}.txt" -o "latest-${_variant}.txt"
        _latest=$(gpg --decrypt "latest-${_variant}.txt" 2>/dev/null | grep -v '^#' | grep . | head -1 | cut -d' ' -f1)
        if [ -z "$_latest" ]; then
            echo "Error: could not determine the latest $_variant" >&2
            exit 1
        fi
        _file=$(basename "$_latest")
        echo "  $_latest" >&2

        for _old in "${_variant}"-20*.tar.xz; do
            [ -e "$_old" ] && [ "$_old" != "$_file" ] || continue
            echo "  removing old archive $_old" >&2
            rm -f "$_old" "$_old.sha256" "$_old.sha256.verified"
        done

        if [ ! -f "$_file" ]; then
            echo "Downloading $_file..." >&2
            curl -fL --progress-bar -O "${_url}/${_latest}" >&2
        fi
        [ -f "$_file.sha256" ] || curl -fsSL -O "${_url}/${_latest}.sha256"

        echo "Verifying the signature and checksum..." >&2
        gpg --quiet --yes --output "$_file.sha256.verified" --decrypt "$_file.sha256" 2>/dev/null
        grep -E "[[:space:]]$_file\$" "$_file.sha256.verified" | sha256sum -c --quiet - >&2
        gpgconf --kill all 2>/dev/null || true
        echo "$_file"
    )
}
