#!/bin/sh
# Step 05: build the initramfs.
#
# The Raspberry Pi kernel is prebuilt (sys-kernel/raspberrypi-image), so
# what the root assembly needs (squashfs, overlayfs, vfat, ext4 and the SD
# card driver) may be modules: they are resolved against the target
# modules.dep with modprobe --show-depends, decompressed (busybox insmod
# does not read .ko.xz) and loaded in order by config/initramfs/init.
# busybox comes from the target with the libraries the target ld.so
# reports. The kernel configuration is extracted to $WORK/kernel.config
# (from configs.ko) for step 06 and for reference.
#
# Produces $WORK/initramfs_2712 (gzip newc cpio, loaded by the firmware via
# config.txt "initramfs initramfs_2712 followkernel"). The cpio is written
# by build/mkcpio.py, which adds /dev/console and /dev/null as synthetic
# entries (device nodes cannot be created in the build namespace).

set -eu
. "${SCRIPT_DIR}/lib.sh"

# Wanted before switch_root; built-in ones are skipped automatically.
# g_cdc: USB gadget serial + network on the USB-C port, loaded early so the
# computer powering the Pi sees it as soon as the kernel runs (and gets a
# rescue shell on it if the root cannot be assembled). Module options come
# from config/overlay/etc/modprobe.d/*.conf, as on the running system.
# g_cdc requests its functions (usb_f_acm, usb_f_ecm) at runtime through
# request_module, invisible to modprobe --show-depends and impossible
# without modprobe in the initramfs: they are listed (and loaded) first.
MODULES="sdhci-brcmstb mmc_block squashfs overlay vfat nls_cp437
nls_iso8859-1 nls_ascii ext4 usb_f_acm usb_f_ecm g_cdc"
# Kernel options reported after extraction (and used by step 06).
OPTIONS="SQUASHFS SQUASHFS_XZ SQUASHFS_ZSTD OVERLAY_FS VFAT_FS
EXT4_FS RD_GZIP DEVTMPFS IKCONFIG"

phase "Extracting the kernel configuration"
ns_sh "$(cat <<'EOS'
[ -e "$TARGET/boot/kernel_2712.img" ] || { echo "no kernel: run step 04 (make rootfs) first" >&2; exit 1; }
kdir=$(ls -d "$TARGET"/lib/modules/*"$1")
configs=$(find "$kdir" -name 'configs.ko*' | head -1)
python3 -I "$PROJECT/build/kconfig.py" "$WORK/kernel.config" \
    "$configs" "$TARGET/boot/kernel_2712.img"
for opt in $2; do
    printf '  CONFIG_%s=%s\n' "$opt" \
        "$(sed -n "s/^CONFIG_$opt=//p" "$WORK/kernel.config" | grep . || echo n)"
done
EOS
)" "$KERNEL_FLAVOUR" "$(echo $OPTIONS)"

phase "Building the initramfs tree"
ns_sh "$(cat <<'EOS'
kver=$(basename "$(ls -d "$TARGET"/lib/modules/*"$1")")
root=$WORK/initramfs
rm -rf "$root"
mkdir -p "$root/bin" "$root/dev" "$root/proc" "$root/sys" "$root/run" \
         "$root/newroot" "$root/etc"

# busybox and the libraries the target dynamic linker resolves for it
cp -L "$TARGET/bin/busybox" "$root/bin/busybox"
chroot "$TARGET" /lib/ld-linux-aarch64.so.1 --list /bin/busybox \
    | awk '{ for (i = 1; i <= NF; i++) if ($i ~ /^\//) print $i }' \
    | while read -r lib; do
        mkdir -p "$root$(dirname "$lib")"
        cp -L "$TARGET$lib" "$root$lib"
        echo "  lib $lib"
    done

# modules in load order, decompressed
: > "$root/etc/modules.order"
for mod in $2; do
    if ! modprobe -d "$TARGET" -S "$kver" --show-depends "$mod" 2>/dev/null; then
        echo "  module $mod: not found" >&2
    fi
done | awk '!seen[$0]++' | while read -r kind path _; do
    case "$kind" in
        builtin) echo "  builtin $path" ;;
        insmod)
            # modprobe -d prints paths with the base directory prefixed
            path=${path#"$TARGET"}
            dst=${path%.xz}
            dst=${dst%.zst}
            mkdir -p "$root$(dirname "$dst")"
            case "$path" in
                *.xz) xz -dc "$TARGET$path" > "$root$dst" ;;
                *.zst) zstd -qdc "$TARGET$path" > "$root$dst" ;;
                *) cp "$TARGET$path" "$root$dst" ;;
            esac
            echo "$dst" >> "$root/etc/modules.order"
            echo "  module ${dst##*/}"
            ;;
    esac
done

# module options, from the rootfs modprobe.d (options <module> <params>)
cat "$PROJECT"/config/overlay/etc/modprobe.d/*.conf 2>/dev/null \
    | sed -n 's/^options[[:space:]]\{1,\}\([^[:space:]]*\)[[:space:]]\{1,\}\(.*\)/\1 \2/p' \
    | while read -r name params; do
        file=$(echo "$name" | tr - _).ko
        if grep -q "/$file\$" "$root/etc/modules.order"; then
            sed -i "s|/$file\$|/$file $params|" "$root/etc/modules.order"
            echo "  options $name $params"
        fi
    done

install -m 755 "$PROJECT/config/initramfs/init" "$root/init"
EOS
)" "$KERNEL_FLAVOUR" "$(echo $MODULES)"

phase "Packing the initramfs"
ns_sh "$(cat <<'EOS'
python3 -I "$PROJECT/build/mkcpio.py" "$WORK/initramfs" "$WORK/initramfs.cpio"
gzip -9 -n -c "$WORK/initramfs.cpio" > "$WORK/initramfs_2712"
rm -f "$WORK/initramfs.cpio"
ls -lh "$WORK/initramfs_2712" | awk '{ print "  initramfs_2712 " $5 }'
EOS
)"
