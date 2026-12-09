#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later

"""Provision the mandatory scanner lock and optional diagnostics; no USB."""
import argparse
import fcntl
import os
from pathlib import Path
import stat
import tempfile


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def exists(path):
    return os.path.lexists(path)


def trusted_directory(path, owner):
    info = path.lstat()
    require(stat.S_ISDIR(info.st_mode) and info.st_uid == owner and
            not info.st_mode & 0o022, f'Insecure directory: {path}')


def trusted_file(path, owner):
    info = path.lstat()
    require(stat.S_ISREG(info.st_mode) and info.st_uid == owner and
            info.st_nlink == 1 and stat.S_IMODE(info.st_mode) in (0o600, 0o660, 0o644),
            f'Insecure lock file: {path}')


def provision(state, gid, owner):
    trusted_directory(state.parent, owner)
    if not exists(state):
        state.mkdir(mode=0o700)
    trusted_directory(state, owner)
    lock = state / 'scanner.lock'
    logs = state / 'logs'

    # Keep the guard directory on installations already migrated. Never
    # create another lock beside a decision-bearing legacy journal.
    old = state / 'motion-trial.journal'
    if exists(old):
        require(stat.S_ISDIR(old.lstat().st_mode),
                'Legacy files detected; retire old tools and resolve legacy state first')
        trusted_directory(old, owner)
        require(not any(old.iterdir()), 'Legacy lock guard directory must be empty')
    require(not any(p.name.startswith(('scan300-trial.journal', 'motion-trial.trace',
                                       'scanner.log', '.scan-journal-'))
                    for p in state.iterdir()),
            'Legacy files detected; resolve legacy state first')

    if exists(logs):
        info = logs.lstat()
        require(stat.S_ISDIR(info.st_mode) and info.st_uid == owner and
                not info.st_mode & 0o007, 'Insecure logs directory')

    if not exists(lock):
        fd = os.open(lock, os.O_RDWR | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o600)
    else:
        trusted_file(lock, owner)
        fd = os.open(lock, os.O_RDWR | os.O_NOFOLLOW | os.O_NONBLOCK)
    try:
        current = os.fstat(fd)
        require(stat.S_ISREG(current.st_mode) and current.st_uid == owner and
                current.st_nlink == 1 and stat.S_IMODE(current.st_mode) in (0o600, 0o660, 0o644),
                'Invalid scanner lock inode')
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise RuntimeError('Scanner lock busy; close frontends/tools before installing') from error

        installed = lock.lstat()
        require((current.st_dev, current.st_ino) == (installed.st_dev, installed.st_ino),
                'Lock pathname changed during setup')
        # A group change (e.g. after a Live boot) must not expose old logs to
        # a different group. Preserve their directory without changing data.
        if exists(logs) and logs.lstat().st_gid != gid:
            archive = Path(tempfile.mkdtemp(prefix='legacy-', dir=state))
            logs.rename(archive / 'logs')
            archive_fd = os.open(archive, os.O_RDONLY | os.O_DIRECTORY)
            try:
                os.fsync(archive_fd)
            finally:
                os.close(archive_fd)
            print(f'Preserved earlier records in {archive}')

        os.fchown(fd, owner, gid)
        # Linux flock(LOCK_EX) works on a read-only descriptor on a local
        # filesystem. All clients share this inode, but only root may write it.
        os.fchmod(fd, 0o644)
        os.fsync(fd)
        if not exists(logs):
            logs.mkdir(mode=0o700)
        os.chown(logs, owner, gid, follow_symlinks=False)
        logs.chmod(0o2770)
        os.chown(state, owner, gid, follow_symlinks=False)
        state.chmod(0o755)
        directory_fd = os.open(state, os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(directory_fd)
        finally:
            os.close(directory_fd)
    finally:
        os.close(fd)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('state', type=Path)
    parser.add_argument('gid', type=int)
    parser.add_argument('--test-prefix', action='store_true',
                        help='Offline installer fixture, owned by the running test user')
    args = parser.parse_args()
    require(args.test_prefix or (os.geteuid() == 0 and
            args.state == Path('/var/lib/opticbook4800')), 'Administrator required')
    provision(args.state, args.gid, os.geteuid() if args.test_prefix else 0)


if __name__ == '__main__':
    try:
        main()
    except (OSError, RuntimeError) as error:
        raise SystemExit(f'Scanner state setup: {error}')
