"""Write a newc cpio archive of a directory tree, plus device nodes.

Device nodes cannot be created inside the unprivileged build namespace, so
the ones the kernel needs before devtmpfs is mounted (/dev/console for the
init stdio, /dev/null) are emitted as synthetic archive entries instead.
Every entry is owned by root, mtimes are kept (reproducible for a given
tree), entries are sorted.

usage: python3 -I mkcpio.py <tree> <output.cpio>
"""

import os
import stat
import sys

DEVICES = [  # path, mode, major, minor
    ("dev/console", stat.S_IFCHR | 0o600, 5, 1),
    ("dev/null", stat.S_IFCHR | 0o666, 1, 3),
]


def header(ino, mode, nlink, mtime, size, rmajor, rminor, name):
    fields = [ino, mode, 0, 0, nlink, mtime, size, 0, 0, rmajor, rminor, len(name) + 1, 0]
    return b"070701" + b"".join(b"%08X" % f for f in fields)


def entry(out, ino, mode, mtime, data=b"", nlink=1, rdev=(0, 0), name=""):
    raw = name.encode()
    out.write(header(ino, mode, nlink, mtime, len(data), rdev[0], rdev[1], raw))
    out.write(raw + b"\0")
    out.write(b"\0" * (-(110 + len(raw) + 1) % 4))
    out.write(data)
    out.write(b"\0" * (-len(data) % 4))


def main(tree, output):
    paths = []
    for root, dirs, files in os.walk(tree):
        dirs.sort()
        for name in sorted(dirs + files):
            paths.append(os.path.relpath(os.path.join(root, name), tree))
    synthetic = {path for path, *_ in DEVICES}
    with open(output, "wb") as out:
        ino = 1
        for rel in sorted(paths):
            if rel in synthetic:
                continue
            full = os.path.join(tree, rel)
            st = os.lstat(full)
            if stat.S_ISLNK(st.st_mode):
                data = os.readlink(full).encode()
            elif stat.S_ISREG(st.st_mode):
                with open(full, "rb") as f:
                    data = f.read()
            elif stat.S_ISDIR(st.st_mode):
                data = b""
            else:
                sys.exit(f"unsupported file type: {rel}")
            nlink = 2 if stat.S_ISDIR(st.st_mode) else 1
            entry(out, ino, st.st_mode, int(st.st_mtime), data, nlink, name=rel)
            ino += 1
        for path, mode, major, minor in DEVICES:
            entry(out, ino, mode, 0, rdev=(major, minor), name=path)
            ino += 1
        entry(out, 0, 0, 0, name="TRAILER!!!")


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    main(sys.argv[1], sys.argv[2])
