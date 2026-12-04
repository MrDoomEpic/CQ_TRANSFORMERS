#!/bin/sh
# Step 06: pack the system and assemble the SD card image.
#
# All in the buildenv with native tools, no loop devices or root needed:
#   system.squashfs   $TARGET minus /boot contents, package metadata and
#                     build caches: the whole system, read-only
#   boot.img          FAT32 "CARBOOT": Pi 5 kernel, device trees, overlays,
#                     initramfs_2712, config.txt, cmdline.txt,
#                     wpa_supplicant.conf, authorized_keys (mkfs.vfat+mcopy)
#   app.img           ext4 "CARAPP": empty application slot store, filled
#                     over the air by car-app (mkfs.ext4 -d)
#   rpi5-car.img      MBR: 1 boot (bootable), 2 system (raw squashfs),
#                     3 app; 4 MiB aligned
#
# The car never writes partitions 1 and 2; partition 3 only while an
# application update runs. Updating the system means flashing the card.
#
# Deliverables in _build/output/<arch>: rpi5-car.img (+ .sha256) and boot/
# (the boot partition contents, for reference).

set -eu
. "${SCRIPT_DIR}/lib.sh"

# Not packed into the squashfs: boot files live on the FAT partition,
# package metadata and caches are build-time only.
SQUASHFS_EXCLUDES="boot/* var/db/pkg var/cache/edb var/cache/binpkgs
var/cache/distfiles var/cache/pixi var/tmp/* tmp/* usr/src etc/portage"
BOOT_MIB=128
APP_MIB=1024
IMAGE_NAME=rpi5-car.img
# MBR disk identifier ("CAR1"); partitions are PARTUUID=43415231-0N
DISK_ID=0x43415231

phase "Packing the system (squashfs)"
ns_sh "$(cat <<'EOS'
[ -e "$WORK/initramfs_2712" ] || { echo "no initramfs: run step 05 (make initramfs) first" >&2; exit 1; }
img=$WORK/image
rm -rf "$img"
mkdir -p "$img/boot" "$img/app/slots"
config=$WORK/kernel.config
# zstd first: nearly the ratio of xz, but much faster to decompress, and
# every read from the root goes through it on the Pi.
if grep -q '^CONFIG_SQUASHFS_ZSTD=y' "$config"; then
    comp="-comp zstd -Xcompression-level 19"
elif grep -q '^CONFIG_SQUASHFS_XZ=y' "$config"; then
    comp="-comp xz"
else
    comp="-comp gzip"
fi
echo "  compression: $comp"
set -f
mksquashfs "$TARGET" "$img/system.squashfs" $comp -b 1M \
    -noappend -no-exports -no-xattrs -quiet -no-progress \
    -wildcards -e $1
set +f
ls -lh "$img/system.squashfs" | awk '{ print "  system.squashfs " $5 }'
EOS
)" "$(echo $SQUASHFS_EXCLUDES)"

phase "Staging the boot partition"
ns_sh "$(cat <<'EOS'
boot=$WORK/image/boot
cp "$TARGET/boot/kernel_2712.img" "$boot/"
cp "$TARGET"/boot/bcm2712*.dtb "$boot/"
cp -r "$TARGET/boot/overlays" "$boot/"
cp "$WORK/initramfs_2712" "$boot/"
cp "$PROJECT"/config/boot/* "$boot/"
echo "  $(ls "$boot"/*.dtb | wc -l) device trees, $(ls "$boot/overlays" | wc -l) overlays"
EOS
)"

phase "Assembling the SD card image"
ns_sh "$(cat <<'EOS'
boot_mib=$1 app_mib=$2 name=$3 disk_id=$4
img=$WORK/image
export MTOOLS_SKIP_CHECK=1
mib=1048576

used=$(du -sb "$img/boot" | cut -f1)
[ $(( (used + mib - 1) / mib + 16 )) -le "$boot_mib" ] \
    || { echo "boot files ($used bytes) do not fit ${boot_mib} MiB" >&2; exit 1; }
rm -f "$img/boot.img"
mkfs.vfat -F 32 -n CARBOOT -C "$img/boot.img" $((boot_mib * 1024)) >/dev/null
mcopy -s -p -m -i "$img/boot.img" "$img/boot"/* ::/
fsck.vfat -n "$img/boot.img" >/dev/null

rm -f "$img/app.img"
mkfs.ext4 -q -L CARAPP -d "$img/app" "$img/app.img" "${app_mib}M"
e2fsck -fn "$img/app.img" >/dev/null

# MBR, 4 MiB alignment: 1 FAT32 LBA (bootable), 2 system, 3 app.
align=8192
sys_bytes=$(stat -c %s "$img/system.squashfs")
sys_sec=$(( (sys_bytes + 4 * mib - 1) / (4 * mib) * 8192 ))
boot_start=$align
boot_sec=$((boot_mib * 2048))
sys_start=$((boot_start + boot_sec))
app_start=$((sys_start + sys_sec))
app_sec=$((app_mib * 2048))
out=$img/$name
rm -f "$out"
truncate -s $(( (app_start + app_sec) * 512 )) "$out"
printf 'label: dos\nlabel-id: %s\nunit: sectors\nstart=%s, size=%s, type=c, bootable\nstart=%s, size=%s, type=83\nstart=%s, size=%s, type=83\n' \
    "$disk_id" "$boot_start" "$boot_sec" "$sys_start" "$sys_sec" "$app_start" "$app_sec" \
    | sfdisk --quiet "$out"
dd if="$img/boot.img" of="$out" bs=512 seek=$boot_start conv=notrunc,sparse status=none
dd if="$img/system.squashfs" of="$out" bs=512 seek=$sys_start conv=notrunc,sparse status=none
dd if="$img/app.img" of="$out" bs=512 seek=$app_start conv=notrunc,sparse status=none
sfdisk -l "$out" | sed -n '/^Device/,$p' | sed 's/^/  /'
EOS
)" "$BOOT_MIB" "$APP_MIB" "$IMAGE_NAME" "$DISK_ID"

phase "Deliverables in ${BUILD_ROOT}/output/${ARCH}"
ns_sh "$(cat <<'EOS'
img=$WORK/image
mkdir -p "$OUTPUT"
rm -rf "$OUTPUT/boot"
cp -r "$img/boot" "$OUTPUT/boot"
mv -f "$img/$1" "$OUTPUT/$1"
cd "$OUTPUT"
sha256sum "$1" > "$1.sha256"
rm -f "$img/boot.img" "$img/app.img" "$img/system.squashfs"
ls -lh "$1" | awk '{ print "  " $9 " " $5 }'
EOS
)" "$IMAGE_NAME"
