#!/bin/sh
# Step 04: install the target rootfs into $TARGET.
#
# Installs the package set from binpkgs (step 03's local ones plus the
# official binhost, signatures verified), runtime deps only, from inside
# the chroot (ROOT=/target), then shapes it into the car image:
#   - prune what a runtime does not need (gcc compilers but not its
#     runtime libraries, static libs, other kernel flavours)
#   - busybox applet links, rootfs overlay (config/overlay), SSH host
#     keys, runlevels
#   - the ROS environment: the "car" environment of ros/pixi.toml (ROS 2
#     Jazzy, libcamera, picamera2, ...) installed from ros/pixi.lock by pixi
#     inside the target root (qemu), at /opt/car
#   - the built-in application: ros/src built with colcon into
#     /opt/car/app (runs when the application partition has none)
#   - ld.so.cache, runtime-path check, smoke test inside the target root
#
# Default: incremental (changed packages only). CLEAN=true, or a target
# without baselayout, wipes $TARGET and installs from scratch.

set -eu
. "${SCRIPT_DIR}/lib.sh"

# Never installed into the target (portage INSTALL_MASK at merge time).
INSTALL_MASK="/usr/include /usr/share/doc /usr/share/man /usr/share/info
/usr/share/gtk-doc /usr/share/locale /usr/share/bash-completion /usr/share/zsh
/usr/share/aclocal /usr/share/pkgconfig /usr/lib64/pkgconfig /usr/share/cmake
/usr/lib64/cmake"

BOOT_SERVICES="syslog usb-gadget watchdog"
DEFAULT_SERVICES="sshd wifi udhcpc.eth0 udhcpc.wlan0 ntpd zenohd car local"
# Stock boot services that do not apply: no keymaps/fonts (busybox), no
# fsck/remount of the overlay root, no swap, the kernel reads the RTC.
DISABLED_BOOT_SERVICES="binfmt fsck hwclock keymaps mtab procfs root
save-keymaps save-termencoding swap sysctl termencoding"
# sysctl: the busybox sysctl has no --system (and there are no settings);
# systemd-tmpfiles-setup-dev: static device nodes, devtmpfs + mdev do that.
DISABLED_SYSINIT_SERVICES="systemd-tmpfiles-setup-dev"

ns_sh '. "$PROJECT/build/chroot.sh"; chroot_portage_config'

phase "Installing packages into the target rootfs"
chroot_sh "$(cat <<'EOS'
export INSTALL_MASK="$1"
if [ "$CLEAN" = true ] || ! ls -d "$TARGET"/var/db/pkg/sys-apps/baselayout-* >/dev/null 2>&1; then
    echo "  installing from scratch"
    find "$TARGET" -mindepth 1 -xdev -delete
    mkdir -p "$TARGET/var/db/pkg" "$TARGET/var/cache/edb"
    # Merged-usr layout, as the 23.0 profile expects (stage3s get it from
    # merge-usr at build time; baselayout only creates the lib links).
    mkdir -p "$TARGET/usr/bin" "$TARGET/usr/lib" "$TARGET/usr/lib64"
    ln -s usr/bin "$TARGET/bin"
    ln -s usr/bin "$TARGET/sbin"
    ln -s bin "$TARGET/usr/sbin"
    ln -s usr/lib "$TARGET/lib"
    ln -s usr/lib64 "$TARGET/lib64"
fi
[ -L "$TARGET/sbin" ] && [ -L "$TARGET/usr/sbin" ] || {
    echo "target is not merged-usr: rebuild with make clean-rootfs" >&2
    exit 1
}
# With ROOT=/target, portage runs its trust helper (getuto) for the target
# root, which needs the Gentoo release keys there. Verification itself uses
# the chroot keyring (BINPKG_GPG_VERIFY_GPG_HOME=/etc/portage/gnupg is not
# ROOT-relative), so both are scaffolding, removed again below.
keys=usr/share/openpgp-keys/gentoo-release.asc
mkdir -p "$TARGET/${keys%/*}"
cp "/$keys" "$TARGET/$keys"
# baselayout first: the acct-* packages need its passwd/group.
emerge --root="$TARGET" --usepkgonly --getbinpkg --quiet --oneshot --noreplace sys-apps/baselayout
emerge --root="$TARGET" --root-deps=rdeps --usepkgonly --getbinpkg \
    --binpkg-changed-deps=n --oneshot --update --changed-use --quiet $PACKAGES
rm -rf "$TARGET/etc/portage/gnupg"
rmdir "$TARGET/etc/portage" 2>/dev/null || true
if ! grep -rqs "^obj /$keys " "$TARGET"/var/db/pkg/*/*/CONTENTS; then
    rm -f "$TARGET/$keys"
    rmdir "$TARGET/${keys%/*}" 2>/dev/null || true
fi
EOS
)" "$(echo $INSTALL_MASK)"

phase "Pruning build-only files"
ns_sh "$(cat <<'EOS'
cd "$TARGET"
# gcc: keep the shared runtime (libstdc++, libgcc_s, libgomp, ...), drop
# the compilers, their data, objects, static and sanitizer libraries.
rm -rf usr/libexec/gcc usr/share/gcc-data usr/*-linux-gnu/gcc-bin usr/*-linux-gnu/binutils-bin
for dir in usr/lib/gcc/*/*; do
    [ -d "$dir" ] || continue
    rm -rf "$dir"/include "$dir"/include-fixed "$dir"/plugin "$dir"/finclude
    rm -f "$dir"/*.o "$dir"/*.a "$dir"/*.spec
    rm -f "$dir"/lib*san.so* "$dir"/libgphobos* "$dir"/libgdruntime*
done
for tool in gcc g++ c++ cc cpp gcov gcov-dump gcov-tool lto-dump gfortran; do
    rm -f "usr/bin/$tool" usr/bin/*-"$tool" usr/bin/*-"$tool"-[0-9]*
done
find usr/lib64 usr/lib -maxdepth 1 \( -name '*.a' -o -name '*.la' \) -delete
# Kernel modules: the Pi 5 flavour only.
for dir in lib/modules/*; do
    case "$dir" in *"$1") ;; *) rm -rf "$dir" ;; esac
done
ls lib/modules | sed 's/^/  modules: /'
EOS
)" "$KERNEL_FLAVOUR"

phase "Installing busybox applet links"
ns_sh "$(cat <<'EOS'
cd "$TARGET"
n=0
for applet in $(chroot "$TARGET" /bin/busybox --list); do
    # Relative links (bin is usr/bin, merged-usr), so -L sees them from the
    # buildenv too on reruns.
    if [ ! -e "bin/$applet" ] && [ ! -L "bin/$applet" ]; then
        ln -s busybox "bin/$applet"
        n=$((n + 1))
    fi
done
echo "  $n applet links"
EOS
)"

phase "Applying the rootfs overlay"
ns_sh "$(cat <<'EOS'
rsync -a --no-A --chmod=D755,F644 --chown=root:root \
    "$PROJECT/config/overlay/" "$TARGET/"
chmod 755 "$TARGET"/etc/init.d/* "$TARGET"/etc/udhcpc.sh \
    "$TARGET"/usr/local/bin/* "$TARGET"/usr/local/sbin/*
cd "$TARGET"
for iface in eth0 wlan0; do
    ln -sfn udhcpc "etc/init.d/udhcpc.$iface"
done
# Root: bash (the ROS environment activation is bash), home in RAM like
# everything else written at runtime.
sed -i 's|^\(root:[^:]*:0:0:[^:]*\):[^:]*:[^:]*$|\1:/root:/bin/bash|' etc/passwd
for sh in /bin/sh /bin/bash; do
    grep -qx "$sh" etc/shells 2>/dev/null || echo "$sh" >> etc/shells
done
[ -L root ] && rm -f root
mkdir -p root
chmod 700 root
# Mount points (baselayout does not create the kernel filesystem ones when
# installed into a ROOT); /boot and /app are mounted by the initramfs.
rm -rf data
mkdir -p app boot proc sys dev run tmp mnt var/tmp opt/car
chmod 1777 tmp var/tmp
ln -sfn ../proc/self/mounts etc/mtab
if [ -e usr/share/zoneinfo/UTC ]; then ln -sfn ../usr/share/zoneinfo/UTC etc/localtime; fi
EOS
)"

phase "Installing the SSH host keys"
ns_sh "$(cat <<'EOS'
# Kept in the build tree ($WORK/secrets, outside the target, survives
# clean-rootfs) so every image build has the same host identity.
keys=$WORK/secrets/ssh
mkdir -p "$keys"
chmod 700 "$WORK/secrets" "$keys"
for type in ed25519 rsa; do
    if [ ! -f "$keys/ssh_host_${type}_key" ]; then
        ssh-keygen -q -t "$type" -N "" -C rpi-car -f "$keys/ssh_host_${type}_key"
        echo "  generated $type host key"
    fi
    install -m 600 "$keys/ssh_host_${type}_key" "$TARGET/etc/ssh/"
    install -m 644 "$keys/ssh_host_${type}_key.pub" "$TARGET/etc/ssh/"
done
ssh-keygen -l -f "$TARGET/etc/ssh/ssh_host_ed25519_key.pub" | sed 's/^/  /'
EOS
)"

phase "Configuring OpenRC runlevels"
ns_sh "$(cat <<'EOS'
cd "$TARGET/etc/runlevels"
add() {
    level=$1
    shift
    for svc in "$@"; do
        [ -e "../init.d/$svc" ] || { echo "missing service $svc" >&2; exit 1; }
        ln -sfn "/etc/init.d/$svc" "$level/$svc"
    done
}
add sysinit mdev
add boot $1
add default $2
for svc in $3; do rm -f "boot/$svc"; done
for svc in $4; do rm -f "sysinit/$svc"; done
rm -f default/netmount
for level in sysinit boot default; do
    echo "  $level: $(ls "$level" | tr '\n' ' ')"
done
EOS
)" "$BOOT_SERVICES" "$DEFAULT_SERVICES" "$(echo $DISABLED_BOOT_SERVICES)" \
    "$DISABLED_SYSINIT_SERVICES"

# Mounts for running programs inside the target root (from the chroot):
# /proc, /dev, the persistent pixi cache, DNS. Paired with target_umount.
TARGET_MOUNT=$(cat <<'EOS'
target_mount() {
    mkdir -p /var/cache/pixi "$TARGET/var/cache/pixi" "$TARGET/proc" "$TARGET/dev"
    mount -t proc proc "$TARGET/proc"
    mount --rbind /dev "$TARGET/dev"
    mount --bind /var/cache/pixi "$TARGET/var/cache/pixi"
    if [ -e "$TARGET/etc/resolv.conf" ] || [ -L "$TARGET/etc/resolv.conf" ]; then
        mv "$TARGET/etc/resolv.conf" "$TARGET/etc/resolv.conf.car"
    fi
    cp /etc/resolv.conf "$TARGET/etc/resolv.conf"
    trap target_umount EXIT
}
target_umount() {
    rm -f "$TARGET/etc/resolv.conf"
    if [ -e "$TARGET/etc/resolv.conf.car" ] || [ -L "$TARGET/etc/resolv.conf.car" ]; then
        mv "$TARGET/etc/resolv.conf.car" "$TARGET/etc/resolv.conf"
    fi
    umount "$TARGET/var/cache/pixi" 2>/dev/null || true
    umount -R "$TARGET/dev" 2>/dev/null || true
    umount "$TARGET/proc" 2>/dev/null || true
}
# in_target <cmd...>: run in the target root with a clean environment
in_target() {
    chroot "$TARGET" /usr/bin/env -i HOME=/tmp/build-home PATH=/usr/bin:/bin \
        LANG=C.UTF-8 PIXI_HOME=/tmp/build-home/.pixi PIXI_CACHE_DIR=/var/cache/pixi \
        SSL_CERT_FILE=/etc/ssl/certs/ca-certificates.crt CONDA_OVERRIDE_GLIBC=2.43 \
        "$@"
}
EOS
)

phase "Installing the ROS environment (pixi, ros/pixi.lock)"
ns_sh "$(cat <<'EOS'
. "$PROJECT/config/build/pixi.txt"
dl=$WORK/dl
bin=$dl/pixi-$PIXI_VERSION-aarch64
mkdir -p "$dl"
if [ ! -x "$bin" ]; then
    url=https://github.com/prefix-dev/pixi/releases/download/$PIXI_VERSION/pixi-aarch64-unknown-linux-musl.tar.gz
    wget -q -O "$dl/pixi.tar.gz" "$url"
    echo "$PIXI_SHA256_aarch64  $dl/pixi.tar.gz" | sha256sum -c --quiet
    tar -xzf "$dl/pixi.tar.gz" -C "$dl" pixi
    mv "$dl/pixi" "$bin"
    rm -f "$dl/pixi.tar.gz"
fi
echo "  pixi $PIXI_VERSION"
mkdir -p "$TARGET/opt/car" "$TARGET/tmp"
install -m 644 "$PROJECT/ros/pixi.toml" "$PROJECT/ros/pixi.lock" "$TARGET/opt/car/"
install -m 755 "$bin" "$TARGET/tmp/pixi"
EOS
)"
chroot_sh "$TARGET_MOUNT
$(cat <<'EOS'
target_mount
log=$TARGET/tmp/pixi-install.log
if ! in_target /tmp/pixi install --frozen -e car --manifest-path /opt/car/pixi.toml > "$log" 2>&1; then
    cat "$log" >&2
    exit 1
fi
grep -v -E 'CEP-42|^ *$' "$log" | sed 's/^/  /' || true
rm -f "$log"
in_target /tmp/pixi shell-hook --frozen -e car --shell bash \
    --manifest-path /opt/car/pixi.toml > "$TARGET/opt/car/activate.sh"
# The hook may point at the temporary pixi binary: not on the car. It also
# hardcodes the PATH of this build: prepend to the caller PATH instead.
sed -i -e '/\/tmp\/pixi/d' \
    -e 's|^export PATH="/opt/car/.pixi/envs/car/bin:.*"$|export PATH="/opt/car/.pixi/envs/car/bin:${PATH}"|' \
    "$TARGET/opt/car/activate.sh"
grep -q '^export PATH="/opt/car/.pixi/envs/car/bin:${PATH}"$' "$TARGET/opt/car/activate.sh" \
    || { echo "activate.sh: unexpected PATH line" >&2; exit 1; }
ln -sfn .pixi/envs/car "$TARGET/opt/car/env"
rm -rf "$TARGET/tmp/pixi" "$TARGET/tmp/build-home"
echo "  $(du -sh "$TARGET/opt/car/.pixi/envs/car" | cut -f1) environment, $(ls "$TARGET/opt/car/env/conda-meta" | grep -c '\.json$') packages"
EOS
)"

phase "Building the built-in application (ros/src)"
ns_sh "$(cat <<'EOS'
rsync -a --delete --no-A --chmod=D755,F644 --chown=root:root \
    --exclude=__pycache__ --exclude='*.pyc' --exclude='*.egg-info' \
    --exclude=.pytest_cache --exclude=/build --exclude=/install --exclude=/log \
    "$PROJECT/ros/src/" "$TARGET/opt/car/src/"
chmod -R a+X "$TARGET/opt/car/src"
hash=$(cd "$TARGET/opt/car/src" && find . -type f -print0 | sort -z | xargs -0 -r cat | sha256sum | cut -c1-12)
echo "built-in $(date -u +%Y%m%dT%H%M%SZ) src:$hash" > "$TARGET/opt/car/VERSION.new"
EOS
)"
chroot_sh "$TARGET_MOUNT
$(cat <<'EOS'
target_mount
rm -rf "$TARGET/opt/car/app"
if ! ls "$TARGET"/opt/car/src/*/package.xml >/dev/null 2>&1; then
    echo "  no packages in ros/src: no built-in application"
    rm -f "$TARGET/opt/car/VERSION.new"
    exit 0
fi
# Not fatal, and packages that fail are left out (--continue-on-error):
# the application is in development, car_bringup includes what is
# installed, and car-deploy replaces it over the air.
if in_target /bin/bash -c '
    . /usr/local/lib/car/env.sh --no-app
    cd /tmp
    colcon --log-base /tmp/colcon-log build --merge-install --continue-on-error \
        --base-paths /opt/car/src --build-base /tmp/colcon-build \
        --install-base /opt/car/app/install \
        --event-handlers console_cohesion- summary+ parallel_status-
' 2>&1 | sed 's/^/  /'; [ -f "$TARGET/opt/car/app/install/setup.bash" ]; then
    mv "$TARGET/opt/car/VERSION.new" "$TARGET/opt/car/app/VERSION"
    echo "  $(cat "$TARGET/opt/car/app/VERSION")"
else
    echo "  WARNING: colcon build failed, the image has no built-in application" >&2
    rm -rf "$TARGET/opt/car/app" "$TARGET/opt/car/VERSION.new"
fi
rm -rf "$TARGET/tmp/colcon-build" "$TARGET/tmp/colcon-log" "$TARGET/tmp/build-home"
EOS
)"

phase "Updating the dynamic linker cache"
chroot_sh 'ldconfig -r "$TARGET"'

phase "Checking the runtime paths (config/build/runtime-paths.txt)"
ns_sh "$(cat <<'EOS'
# Resolved inside the target root, so merged-usr links count.
missing=$(sed -e 's/#.*//' -e '/^[[:space:]]*$/d' "$PROJECT/config/build/runtime-paths.txt" \
    | chroot "$TARGET" /bin/sh -c 'while read -r p; do [ -e "$p" ] || echo "$p"; done')
if [ -n "$missing" ]; then
    echo "missing in the target:" >&2
    printf '  %s\n' $missing >&2
    exit 1
fi
echo "  $(grep -cvE '^[[:space:]]*(#|$)' "$PROJECT/config/build/runtime-paths.txt") paths present"
EOS
)"

phase "Smoke-testing the ROS environment inside the target root"
chroot_sh "$TARGET_MOUNT
$(cat <<'EOS'
target_mount
in_target /bin/bash -c '
. /usr/local/lib/car/env.sh
python3 - <<PY
import importlib
for name in ("rclpy", "numpy", "cv2", "onnxruntime", "libcamera", "picamera2",
             "simplejpeg", "gpiod", "smbus2", "cv_bridge", "vision_msgs.msg"):
    mod = importlib.import_module(name)
    print("  ok", name, getattr(mod, "__version__", ""))
PY
echo "  $(ros2 pkg list | wc -l) ROS packages, RMW $RMW_IMPLEMENTATION"
'
EOS
)"

ns_sh 'du -sh --exclude=./boot --exclude=./var/db "$TARGET" | sed "s/^/  /"'
