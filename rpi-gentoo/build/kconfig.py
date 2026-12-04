"""Extract the kernel configuration embedded by CONFIG_IKCONFIG.

The Raspberry Pi kernels build it as a module (configs.ko, often .ko.xz);
it can also be built into the kernel image. Tries each source in order and
writes the first configuration found.

usage: python3 -I kconfig.py <output> <configs.ko[.xz] | Image>...
"""

import gzip
import lzma
import sys


def extract(path):
    with open(path, "rb") as f:
        data = f.read()
    if path.endswith(".xz"):
        data = lzma.decompress(data)
    start = data.find(b"IKCFG_ST")
    end = data.find(b"IKCFG_ED", start)
    if start < 0 or end < 0:
        return None
    return gzip.decompress(data[start + 8:end])


def main(output, sources):
    for src in sources:
        if not src:
            continue
        config = extract(src)
        if config:
            with open(output, "wb") as f:
                f.write(config)
            print("  kernel config from", src.rsplit("/", 1)[-1])
            return
    sys.exit("kernel config not found (CONFIG_IKCONFIG off?)")


if __name__ == "__main__":
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    main(sys.argv[1], sys.argv[2:])
