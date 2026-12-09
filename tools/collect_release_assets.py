#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
"""Collect the two tested reference packages, without changing package bytes."""
import argparse
import hashlib
from pathlib import Path
import re
import shutil

TARGETS = ("deb12", "fc44")
COMPONENT = "opticbook4800-sane"


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def collect(artifacts, output, tag, commit):
    # Tags include the native packaging revision. Replace Debian/RPM '~'
    # with '-' only in the downloadable filename, not the package metadata.
    if not re.fullmatch(r"v[0-9]+\.[0-9]+\.[0-9]+(?:-pre[0-9]+)?-[0-9]+", tag):
        raise ValueError("Expected vMAJOR.MINOR.PATCH[-preN]-REV tag")
    if not re.fullmatch(r"[0-9a-f]{40}", commit):
        raise ValueError("Invalid source commit")
    version = tag[1:].replace("-pre", "~pre")
    expected = {f"{COMPONENT}-{target}" for target in TARGETS}
    if {p.name for p in artifacts.iterdir()} != expected:
        raise ValueError("Expected exactly the two reference artifact directories")
    records = []
    for target in TARGETS:
        directory = artifacts / f"{COMPONENT}-{target}"
        if (directory / "source-commit.txt").read_text().strip() != commit:
            raise ValueError(f"{target}: source commit mismatch")
        deb = target == "deb12"
        original = (f"{COMPONENT}_{version}~{target}_amd64.deb" if deb else
                    f"{COMPONENT}-{version}.{target}.x86_64.rpm")
        package = directory / original
        binaries = [p.name for p in directory.iterdir() if p.suffix in (".deb", ".rpm")]
        if binaries != [original]:
            raise ValueError(f"{target}: wrong package version, architecture or count: {binaries}")
        checksum = digest(package)
        if (directory / "SHA256SUMS").read_text().split() != [checksum, original]:
            raise ValueError(f"{target}: SHA256 mismatch")
        # Generic download names: the original reference-build suffix stays
        # inside the native package metadata. No repackaging or byte changes.
        filename = (f"{COMPONENT}_{tag[1:]}_amd64.deb" if deb else
                    f"{COMPONENT}-{tag[1:]}.x86_64.rpm")
        records.append((package, filename, checksum))
    # Do not produce even a partial asset set until every input is verified.
    output.mkdir()
    for package, filename, checksum in records:
        destination = output / filename
        shutil.copyfile(package, destination)
        if digest(destination) != checksum:
            raise ValueError(f"{filename}: copy checksum mismatch")
    (output / "SHA256SUMS").write_text("".join(
        f"{checksum}  {filename}\n" for _, filename, checksum in records))
    provenance = f"Source commit: {commit}\n"
    (output / "source-commit.txt").write_text(provenance)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("artifacts", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("tag")
    parser.add_argument("commit")
    args = parser.parse_args()
    try:
        collect(args.artifacts, args.output, args.tag, args.commit)
    except (ValueError, OSError) as error:
        parser.exit(1, f"Release assets: {error}\n")


if __name__ == "__main__":
    main()
