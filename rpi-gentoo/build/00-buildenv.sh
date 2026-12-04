#!/bin/sh
# Step 00: create the isolated build namespace from an amd64 stage3.
#
# User namespace + pivot_root, no root required. Checks host support
# (subuid mapping, a binfmt_misc instance private to the user namespace)
# and tools, downloads and verifies the latest amd64 glibc stage3 into
# _build/stage3, then starts the holder (ns-init.sh): stage3 extracted into
# the persistent _build/buildenv (once), /mnt/project + /mnt/output +
# /mnt/stage3 + system mounts, pivot_root, binfmt_misc, sleep infinity.
#
# Re-running stops any existing namespace and starts a new one over the
# same buildenv. With CLEAN=true the buildenv (and with it the chroot and
# the target rootfs, which live inside it) is wiped and re-extracted.

set -eu
. "${SCRIPT_DIR}/lib.sh"

BUILDENV="${BUILD_ROOT}/buildenv"

phase "Checking host support"
if ! unshare -rm --map-auto true 2>/dev/null; then
    echo "Error: User namespaces with subuid/subgid mapping not available."
    echo "Ensure /etc/subuid and /etc/subgid have entries for your user."
    exit 1
fi
if ! unshare -rm --map-auto sh -c 'mount -t binfmt_misc binfmt_misc /proc/sys/fs/binfmt_misc' 2>/dev/null; then
    echo "Error: binfmt_misc cannot be mounted inside a user namespace."
    echo "Needs Linux 6.7+ with CONFIG_BINFMT_MISC (module loaded or built in)."
    exit 1
fi
for cmd in curl tar sha256sum gpg unshare nsenter; do
    if ! command -v "$cmd" >/dev/null 2>&1; then
        echo "Error: Required command '$cmd' not found"
        exit 1
    fi
done

sh "${SCRIPT_DIR}/ns-stop.sh"

STAGE3_FILE=$(fetch_stage3 "$BUILDENV_STAGE3_URL" "$BUILDENV_STAGE3_VARIANT")

phase "Starting the build namespace"
[ "$CLEAN" = true ] && echo "CLEAN=true: wiping the buildenv (chroot and target included)"
mkdir -p "$NS_DIR" "$BUILDENV" "${BUILD_ROOT}/output"
rm -f "${BUILD_ROOT}/output/.ns-ready"

NS_LOG="${NS_DIR}/init.log"
export BUILDENV NS_LOG
export STAGE3_FILE="${BUILD_ROOT}/stage3/${STAGE3_FILE}"
export STAGE3_DIR="${BUILD_ROOT}/stage3"
export OUTPUT_ROOT="${BUILD_ROOT}/output"
export FRESH="$CLEAN"
export BINFMT_NAME="$QEMU" BINFMT_LINE

# GID 0 inside the namespace maps to our primary group: when the build tree
# belongs to another of our groups, switch to it first (shadow sg) so writes
# to /mnt/output land with the right group on the host.
UNSHARE="exec unshare -rmp --map-auto --fork /bin/sh ${SCRIPT_DIR}/ns-init.sh"
BUILD_GROUP=$(stat -L -c %G "$BUILD_ROOT")
if [ "$BUILD_GROUP" = "$(id -gn)" ]; then
    sh -c "$UNSHARE" </dev/null >/dev/null 2>&1 &
else
    sg "$BUILD_GROUP" -c "$UNSHARE" </dev/null >/dev/null 2>&1 &
fi
HOLDER_PID=$!

echo "Preparing the buildenv (the first extraction takes a few minutes)..."
while [ ! -e "${BUILD_ROOT}/output/.ns-ready" ]; do
    if ! kill -0 "$HOLDER_PID" 2>/dev/null; then
        echo "Error: namespace setup failed:"
        cat "$NS_LOG" 2>/dev/null
        rm -rf "$NS_DIR"
        exit 1
    fi
    sleep 0.5
done
rm -f "${BUILD_ROOT}/output/.ns-ready"

# The namespace holder is the child of unshare --fork (pid 1 inside).
CHILD_PID=$(cut -d' ' -f1 "/proc/${HOLDER_PID}/task/${HOLDER_PID}/children")
if [ -z "$CHILD_PID" ]; then
    echo "Error: Could not find namespace child process"
    kill "$HOLDER_PID" 2>/dev/null || true
    rm -rf "$NS_DIR"
    exit 1
fi
echo "$CHILD_PID" > "${NS_DIR}/pid"

echo ""
echo "Build namespace started (PID $CHILD_PID), host root not visible inside"
echo "  /              -> ${BUILDENV} (amd64 buildenv)"
echo "  /mnt/project   -> ${PROJECT_ROOT} (read-only)"
echo "  /mnt/output    -> ${BUILD_ROOT}/output"
echo "  /mnt/stage3    -> ${BUILD_ROOT}/stage3 (read-only)"
echo "  /work/${ARCH}/chroot -> target-arch build chroot"
echo "  /target/${ARCH}  -> target rootfs"
echo "Run 'make stop' when finished"
