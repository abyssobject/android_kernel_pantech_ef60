#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Build a Qualcomm QCDT v2 dt.img (equivalent of CAF `dtbTool -2 -p <dtc> -s 2048`)
from mainline DTBs, as expected by the Pantech MSM8974 LK (BOARD_KERNEL_SEPARATED_DT).

QCDT v2 layout (CAF dtbtool.c):
  "QCDT" | u32 version=2 | u32 num_entries
  entries: u32 chipset, u32 platform, u32 subtype, u32 soc_rev, u32 offset, u32 size
  u32 0 (terminator), pad to page size, then each DTB padded to page size.
qcom,msm-id is parsed as 3-cell <chipset platform soc_rev> (subtype 0), or 2-cell
<chipset soc_rev> combined with qcom,board-id <platform subtype>.
"""
import struct, sys, subprocess, argparse

def prop_cells(dtc, dtb, path, prop):
    out = subprocess.run([dtc, "-I", "dtb", "-O", "dts", dtb], capture_output=True, text=True, check=True).stdout
    # find root-level property
    import re
    m = re.search(r"^\t%s = (<[^;]*>);" % re.escape(prop), out, re.M)
    if not m:
        return None
    groups = re.findall(r"<([^>]*)>", m.group(1))
    cells = []
    for g in groups:
        cells += [int(x, 0) for x in g.split()]
    return cells

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-o", required=True)
    ap.add_argument("-s", type=int, default=2048)
    ap.add_argument("--dtc", default="dtc")
    ap.add_argument("dtbs", nargs="+")
    a = ap.parse_args()
    page = a.s
    entries = []  # (chipset, platform, subtype, rev, dtb_index)
    blobs = []
    for i, d in enumerate(a.dtbs):
        blobs.append(open(d, "rb").read())
        msm = prop_cells(a.dtc, d, "/", "qcom,msm-id")
        if not msm:
            sys.exit("%s: no qcom,msm-id" % d)
        board = prop_cells(a.dtc, d, "/", "qcom,board-id")
        if len(msm) % 3 == 0 and not board:
            for j in range(0, len(msm), 3):
                entries.append((msm[j], msm[j + 1], 0, msm[j + 2], i))
        elif len(msm) % 2 == 0 and board:
            for j in range(0, len(msm), 2):
                for k in range(0, len(board), 2):
                    entries.append((msm[j], board[k], board[k + 1], msm[j + 1], i))
        else:
            sys.exit("%s: unsupported msm-id/board-id layout" % d)
    entries.sort(key=lambda e: (e[0], e[1], e[2], e[3]))
    hdr_len = 12 + 24 * len(entries) + 4
    pad = lambda n: (n + page - 1) // page * page
    off = pad(hdr_len)
    dtb_off = {}
    for i, b in enumerate(blobs):
        dtb_off[i] = (off, pad(len(b)))
        off += pad(len(b))
    out = bytearray(b"QCDT" + struct.pack("<II", 2, len(entries)))
    for c, p, s, r, i in entries:
        o, sz = dtb_off[i]
        out += struct.pack("<6I", c, p, s, r, o, sz)
    out += struct.pack("<I", 0)
    out += b"\0" * (pad(hdr_len) - len(out))
    for i, b in enumerate(blobs):
        out += b + b"\0" * (dtb_off[i][1] - len(b))
    open(a.o, "wb").write(out)
    for e in entries:
        print("entry chipset=%d platform=%d subtype=%d rev=0x%x -> %s" % (e[0], e[1], e[2], e[3], a.dtbs[e[4]]))
    print("wrote %s (%d bytes)" % (a.o, len(out)))

if __name__ == "__main__":
    main()
