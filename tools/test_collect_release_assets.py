# SPDX-License-Identifier: GPL-2.0-or-later
import hashlib
from pathlib import Path
import tempfile
import unittest

import collect_release_assets as release


class ReleaseAssetsTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.artifacts = self.root / "artifacts"
        self.output = self.root / "assets"
        self.artifacts.mkdir()
        self.tag = "v0.1.0-pre1-4"
        self.commit = "a" * 40
        self.packages = []
        for target in release.TARGETS:
            directory = self.artifacts / f"{release.COMPONENT}-{target}"
            directory.mkdir()
            version = self.tag[1:].replace("-pre", "~pre")
            if target.startswith(("deb", "ubuntu")):
                name = f"{release.COMPONENT}_{version}~{target}_amd64.deb"
            else:
                name = f"{release.COMPONENT}-{version}.{target}.x86_64.rpm"
            package = directory / name
            package.write_bytes(target.encode())
            checksum = hashlib.sha256(package.read_bytes()).hexdigest()
            (directory / "SHA256SUMS").write_text(f"{checksum}  {name}\n")
            (directory / "source-commit.txt").write_text(self.commit + "\n")
            self.packages.append(package)

    def collect(self):
        release.collect(self.artifacts, self.output, self.tag, self.commit)

    def reject(self):
        with self.assertRaises((ValueError, OSError)):
            self.collect()
        self.assertFalse(self.output.exists())

    def test_complete_set(self):
        self.collect()
        self.assertEqual(len(list(self.output.iterdir())), 4)
        checksums = dict((name, checksum) for checksum, name in
                         (line.split() for line in (self.output / "SHA256SUMS").read_text().splitlines()))
        for package in self.packages:
            name = (f"{release.COMPONENT}_{self.tag[1:]}_amd64.deb"
                    if package.suffix == ".deb" else
                    f"{release.COMPONENT}-{self.tag[1:]}.x86_64.rpm")
            self.assertEqual((self.output / name).read_bytes(), package.read_bytes())
            self.assertEqual(checksums[name], release.digest(package))
        self.assertIn(self.commit, (self.output / "source-commit.txt").read_text())

    def test_missing_target(self):
        self.packages[0].parent.rename(self.artifacts / "wrong-target")
        self.reject()

    def test_tampered_binary(self):
        self.packages[-1].write_bytes(b"tampered")
        self.reject()

    def test_wrong_source(self):
        (self.packages[0].parent / "source-commit.txt").write_text("c" * 40)
        self.reject()

    def test_wrong_tag_version(self):
        self.tag = "v9.0.0-1"
        self.reject()

    def test_wrong_architecture(self):
        package = self.packages[0]
        package.rename(package.with_name(package.name.replace("amd64", "arm64")))
        self.reject()

    def test_extra_binary(self):
        (self.packages[0].parent / "extra.deb").touch()
        self.reject()

    def test_extra_target(self):
        (self.artifacts / f"{release.COMPONENT}-deb13").mkdir()
        self.reject()

    def test_wrong_reference_suffix(self):
        package = self.packages[1]
        package.rename(package.with_name(package.name.replace(".fc44.", ".fc45.")))
        self.reject()

    def test_wrong_checksum_record(self):
        (self.packages[0].parent / "SHA256SUMS").write_text("0" * 64 + "  wrong.deb\n")
        self.reject()
