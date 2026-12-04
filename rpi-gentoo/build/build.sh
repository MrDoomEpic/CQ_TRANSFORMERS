#!/bin/sh
# Build orchestration - single entry point for all build operations
#
# Usage: make <target> (or build/build.sh <target> [end])
#
# Build steps (in order):
#   buildenv    Create the build namespace (amd64 stage3, persistent on disk)
#   portage     Sync the gentoo tree, host tools, qemu-user + binfmt
#   chroot      Target-arch build chroot (arm64 stage3 run through qemu)
#   packages    Binary packages for the target (binhost, quickpkg, builds)
#   rootfs      Install the target rootfs, firmware, kernel, ROS environment
#   initramfs   Initramfs (squashfs + overlay root)
#   image       System squashfs + SD card image (boot, system, app)
#
# Other targets:
#   all         Run all build steps (with CLEAN=true)
#   run         Run command in build namespace
#   stop        Stop build namespace
#
# Steps can be specified by name or number (00-06).
# Use dashes in make targets for ranges: make chroot-rootfs
#
# Examples:
#   make all                              run all steps
#   make packages                         run single step
#   make chroot-rootfs                    run chroot through rootfs
#   make initramfs+                       run initramfs through end
#   make clean-rootfs                     run rootfs with CLEAN=true
#   make run -- emerge -pv                run command in namespace

set -eu

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
PROJECT_ROOT="$(dirname "$SCRIPT_DIR")"
BUILD_ROOT="${BUILD_ROOT:-${PROJECT_ROOT}/_build}"
NS_DIR="${BUILD_ROOT}/.ns"
ARCH="${ARCH:-arm64}"
CLEAN="${CLEAN:-false}"
export SCRIPT_DIR PROJECT_ROOT BUILD_ROOT NS_DIR ARCH CLEAN

# Ensure per-arch output dir exists (bind-mounted into namespace as /mnt/output)
mkdir -p "${BUILD_ROOT}/output/${ARCH}"

# Read per-arch package list
WORLD_FILE="${PROJECT_ROOT}/config/build/packages/world.${ARCH}.txt"
if [ ! -f "$WORLD_FILE" ]; then
    echo "Error: package list not found: $WORLD_FILE" >&2
    exit 1
fi
PACKAGES=$(sed -e 's/#.*//' "$WORLD_FILE" | tr -s ' \t\n' ' ' | sed 's/^ //; s/ $//')
export PACKAGES

STEPS="buildenv portage chroot packages rootfs initramfs image"
FILES="00-buildenv 01-portage 02-chroot 03-packages 04-rootfs 05-initramfs 06-image"
for LAST_STEP in $STEPS; do :; done

resolve_step() {
    _i=0
    for _s in $STEPS; do
        _num=$(printf "%02d" $_i)
        if [ "$_s" = "$1" ] || [ "$_num" = "$1" ] || [ "$_i" = "$1" ]; then
            echo "$_s"
            return 0
        fi
        _i=$((_i + 1))
    done
    echo "Unknown target: $1 (steps: $STEPS)" >&2
    return 1
}

run_range() {
    _active=false
    set -- "$1" "$2" $FILES
    _start="$1" _end="$2"; shift 2
    for _s in $STEPS; do
        _f="$1"; shift
        [ "$_s" = "$_start" ] && _active=true
        if $_active; then
            _t0=$(date +%s)
            printf '\n================ [%s] ================\n' "$_f"
            STEP="$_s" sh "${SCRIPT_DIR}/${_f}.sh"
            _t=$(( $(date +%s) - _t0 ))
            printf '\n==> %s: done in %dm%02ds\n' "$_s" $((_t / 60)) $((_t % 60))
        fi
        [ "$_s" = "$_end" ] && return 0
    done
}

TARGET="${1:-all}"
shift 2>/dev/null || true

# Handle clean prefix: make clean-rootfs -> build.sh clean rootfs
if [ "$TARGET" = "clean" ]; then
    CLEAN=true
    TARGET="${1:-all}"
    shift 2>/dev/null || true
fi

case "$TARGET" in
    run)
        exec sh "${SCRIPT_DIR}/ns-run.sh" "$@"
        ;;
    stop)
        exec sh "${SCRIPT_DIR}/ns-stop.sh"
        ;;
    help|-h|--help)
        sed -n '2,/^$/s/^# \{0,1\}//p' "$0"
        ;;
    all)
        CLEAN=true
        run_range buildenv "$LAST_STEP"
        ;;
    *+)
        name=$(resolve_step "${TARGET%+}")
        run_range "$name" "$LAST_STEP"
        ;;
    *)
        name=$(resolve_step "$TARGET")
        if [ -n "${1:-}" ]; then
            end=$(resolve_step "$1")
            run_range "$name" "$end"
        else
            run_range "$name" "$name"
        fi
        ;;
esac
