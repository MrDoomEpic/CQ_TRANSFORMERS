#!/bin/sh
# Step 02: set up the target-arch build chroot.
#
# Downloads and verifies the latest target stage3 (host side, into
# _build/stage3, seen inside as /mnt/stage3), extracts it to $CHROOT once
# (re-extracted on CLEAN=true or a newer stage3), and installs the target
# portage configuration. The chroot runs through the qemu-user binfmt_misc
# entry from step 01; it shares the buildenv gentoo tree and distfiles
# (chroot.sh), keeps the stage3 default arm64 profile, and pulls prebuilt
# packages from the official arm64 binhost.
#
# FEATURES=binpkg-request-signature rejects unsigned binpkgs, local ones
# included, so the chroot gets a local signing key, trusted the way getuto
# trusts the Gentoo release keys (lsigned by its local trust anchor).
#
# The chroot is the build environment for everything target-side: step 03
# builds binpkgs in it (ROOT=/), step 04 installs the target from them
# (ROOT=/target).

set -eu
. "${SCRIPT_DIR}/lib.sh"

NAME=$(fetch_stage3 "$CHROOT_STAGE3_URL" "$CHROOT_STAGE3_VARIANT")

phase "Extracting the target stage3 into the chroot"
ns_sh "$(cat <<'EOS'
[ -e "/proc/sys/fs/binfmt_misc/$2" ] || {
    echo "qemu not registered: run step 01 (make portage) first" >&2
    exit 1
}
. "$PROJECT/build/chroot.sh"
marker="$CHROOT/.chroot-stage3"
if [ "$CLEAN" = true ] || [ ! -f "$marker" ] || [ "$(cat "$marker")" != "$1" ]; then
    chroot_umount
    rm -rf --one-file-system "$CHROOT"
    mkdir -p "$CHROOT"
    echo "  extracting $1"
    tar xpf "/mnt/stage3/$1" -C "$CHROOT" \
        --xattrs-include="*.*" --numeric-owner --exclude=./dev
    echo "$1" > "$marker"
else
    echo "  reusing the chroot ($1)"
fi
EOS
)" "$NAME" "$QEMU"

phase "Installing the target portage configuration"
ns_sh "$(cat <<'EOS'
. "$PROJECT/build/chroot.sh"
chroot_portage_config
# Empty local repo until step 03 fills it (repos.conf/local.conf).
repo=$CHROOT/var/db/repos/local
mkdir -p "$repo/metadata" "$repo/profiles"
printf 'masters = gentoo\nthin-manifests = true\n' > "$repo/metadata/layout.conf"
echo local > "$repo/profiles/repo_name"
EOS
)"

phase "Setting up the local binpkg signing key"
chroot_sh "$(cat <<'EOS'
getuto
export GNUPGHOME=/root/.gnupg
fpr_file=$GNUPGHOME/binpkg-signing.fpr
if [ ! -s "$fpr_file" ]; then
    mkdir -p -m 700 "$GNUPGHOME"
    gpg --batch --passphrase '' --quick-gen-key \
        "rpi-gentoo local binpkg signing <binpkg@localhost>" ed25519 sign never 2>/dev/null
    gpg --list-secret-keys --with-colons | awk -F: '/^fpr/ { print $10; exit }' > "$fpr_file"
fi
fpr=$(cat "$fpr_file")
echo "  key $fpr"
verify=/etc/portage/gnupg
if ! gpg --homedir "$verify" --list-keys "$fpr" >/dev/null 2>&1; then
    gpg --export "$fpr" | gpg --homedir "$verify" --batch --quiet --import
    gpg --homedir "$verify" --batch --yes --no-tty --pinentry-mode loopback \
        --passphrase-file "$verify/pass" --quick-lsign-key "$fpr"
fi
# Verification runs with --no-auto-check-trustdb and cannot write the
# trustdb: refresh it here so the lsign makes the key valid.
gpg --homedir "$verify" --batch --check-trustdb 2>/dev/null
gpg --homedir "$verify" --list-keys --with-colons "$fpr" \
    | awk -F: '/^pub/ { print "  validity: " $2 }'
EOS
)"
# Again, now that the key exists: appends the signing settings.
ns_sh '. "$PROJECT/build/chroot.sh"; chroot_portage_config'

phase "Checking the chroot runs through qemu"
chroot_sh "$(cat <<'EOS'
echo "  machine: $(uname -m)"
echo "  $(ldd --version | head -1)"
emerge --info 2>/dev/null | grep -E '^(CHOST|ACCEPT_KEYWORDS|MAKEOPTS)' | sed 's/^/  /'
grep -h '^BINPKG_GPG_SIGNING_KEY' /etc/portage/make.conf | sed 's/^/  /'
sed -n 's/^sync-uri *= */  binhost: /p' /etc/portage/binrepos.conf/*.conf
EOS
)"
