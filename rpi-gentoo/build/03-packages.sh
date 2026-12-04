#!/bin/sh
# Step 03: prepare binary packages for the target rootfs.
#
# Everything target-side runs in the chroot. First the local overlay
# (config/build/overlay, local ebuilds if any) is synced in and its
# Manifests generated (which fetches and hashes the
# sources). Then the target set is resolved exactly as step 04 will
# install it (ROOT=/target, runtime deps only, binpkgs allowed) and every
# package that would need compiling is covered, cheapest first:
#
#   1. quickpkg: the chroot stage3 already has it installed at that
#      version (glibc, gcc, openssl, ...): package the installed copy.
#   2. build: compile in the chroot (ROOT=/) with FEATURES=buildpkg.
#
# Prebuilt packages from the official binhost are fetched by step 04.
# Local binpkgs are signed with the chroot key from step 02, so
# binpkg-request-signature accepts them alongside the Gentoo-signed ones.
#
# Idempotent: a second run finds everything as a binpkg. CLEAN=true
# rebuilds the compiled packages from source.

set -eu
. "${SCRIPT_DIR}/lib.sh"

# Resolve the target set; ebuild_atoms lists what would be compiled.
RESOLVE=$(cat <<'EOS'
# --binpkg-changed-deps=n: quickpkg copies of stage3 packages record the
# dependency strings of the ebuild revision they were built from; newer
# revisions changing those strings do not change the installed files.
resolve() {
    emerge --pretend --color=n --root="$TARGET" --root-deps=rdeps \
        --usepkg --getbinpkg --binpkg-changed-deps=n --oneshot $PACKAGES
}
ebuild_atoms() {
    sed -n 's/^\[ebuild[^]]*\] \([^ :]*\).*/=\1/p'
}
EOS
)

phase "Syncing the portage configuration, local overlay and Manifests"
ns_sh '. "$PROJECT/build/chroot.sh"; chroot_portage_config'
chroot_sh "$(cat <<'EOS'
rsync -a --delete --no-A --chmod=D755,F644 \
    --exclude=/metadata --exclude=/profiles \
    "$PROJECT/config/build/overlay/" /var/db/repos/local/
for ebuild in /var/db/repos/local/*/*/*.ebuild; do
    [ -e "$ebuild" ] || continue
    echo "  ${ebuild#/var/db/repos/local/}"
    ebuild "$ebuild" manifest >/dev/null
done
EOS
)"

phase "Packaging what the chroot already has installed (quickpkg)"
chroot_sh "$RESOLVE
$(cat <<'EOS'
atoms=$(resolve | ebuild_atoms)
installed=$(python3 -c 'import sys, portage
vardb = portage.db["/"]["vartree"].dbapi
print(" ".join(a for a in sys.argv[1:] if vardb.match(a)))' $atoms)
if [ -n "$installed" ]; then
    for atom in $installed; do echo "  $atom"; done
    quickpkg --include-config=y $installed >/dev/null
else
    echo "  nothing to package"
fi
EOS
)"

phase "Resolving the target set again"
TO_BUILD=$(chroot_sh "$RESOLVE
$(cat <<'EOS'
resolved=$(resolve)
printf '%s\n' "$resolved" | grep -E '^\[(ebuild|binary)' \
    | sed 's/^\[\([a-z]*\)[^]]*\] \([^ ]*\).*/  \1 \2/' >&2
printf '%s\n' "$resolved" | ebuild_atoms
EOS
)")

if [ -z "$TO_BUILD" ]; then
    echo "  everything is available as a binary package"
    exit 0
fi

phase "Building $(echo $TO_BUILD | wc -w) packages in the chroot"
for atom in $TO_BUILD; do echo "  $atom"; done
# Clean: rebuild from source even when a local binpkg exists, by excluding
# the packages (cat/pn, from the portage version parser) from --usepkg.
# Otherwise --update --changed-use skips what the chroot already has with
# the configured USE, but rebuilds what it has with other flags (a stage3
# package whose USE the target config changes).
chroot_sh "$(cat <<'EOS'
if [ "$CLEAN" = true ]; then
    keys=$(python3 -c 'import sys, portage.versions as v
print(" ".join(v.cpv_getkey(a.lstrip("=")) for a in sys.argv[1:]))' "$@")
    set -- --usepkg-exclude "$keys" "$@"
else
    set -- --update --changed-use "$@"
fi
emerge --oneshot --verbose --usepkg --getbinpkg --binpkg-changed-deps=n --buildpkg "$@"
EOS
)" $TO_BUILD
