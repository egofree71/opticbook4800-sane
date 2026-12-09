#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0-or-later
# Build binary RPMs from a committed tree, on the target distribution.
# The temporary source archive is local only, never a release artifact.
set -euo pipefail
cd "$(dirname "$0")/.."
if (( $# != 0 )); then echo "Usage: $0" >&2; exit 2; fi
if (( EUID == 0 )); then echo 'Build RPMs as an ordinary user.' >&2; exit 1; fi
command -v rpmbuild >/dev/null || { echo 'Install rpm-build first.' >&2; exit 1; }
if [[ -n "$(git status --porcelain --untracked-files=no)" ]]; then
    echo 'Commit tracked changes before building the RPM from HEAD.' >&2
    exit 1
fi
name=opticbook4800-sane
top=$(mktemp -d)
trap 'rm -rf -- "$top"' EXIT
mkdir -p "$top"/{BUILD,BUILDROOT,RPMS,SOURCES,SPECS,SRPMS}
spec="$top/SPECS/$name.spec"
git show "HEAD:rpm/$name.spec" > "$spec"
version=$(awk '$1 == "Version:" { print $2; exit }' "$spec")
[[ "$version" =~ ^[0-9][0-9A-Za-z.~+]*$ ]] || { echo 'Invalid RPM version.' >&2; exit 1; }
git archive --format=tar.gz --prefix="$name-$version/" HEAD > "$top/SOURCES/$name-$version.tar.gz"
rpmbuild -bb --define "_topdir $top" "$spec"
mkdir -p build/rpm
mapfile -d '' packages < <(find "$top/RPMS" -type f -name '*.rpm' -print0)
(( ${#packages[@]} > 0 )) || { echo 'No binary RPM produced.' >&2; exit 1; }
for package in "${packages[@]}"; do
    install -m 0644 "$package" "build/rpm/$(basename "$package")"
    printf 'Built %s\n' "build/rpm/$(basename "$package")"
done
