#!/usr/bin/env python3
"""Independent golden model + vector generator / log comparator for hum_pct_top.

Modes
-----
gen  --seed S --cmd FILE --exp FILE
    Emit a single-cycle-command script for tb_cosim.v AND the expected output
    log produced by this independent (transaction-level) model.

cmp  --exp FILE --act FILE
    Compare an expected log (from `gen`) against the tb_cosim output log.

The command script is whitespace separated, one command per line:
    S <v> <gap>      one 10-bit sample (gap is accepted by the executor only)
    F <id>           pulse frame_end and wait for the publication
    R <addr>         bus read (decimal address); logs "RD <addr> <hex32>"
    W <addr> <data>  bus write (decimal addr/data)
    P <0|1>          bus_pause level
    T <n>            wait n clock cycles

The golden model intentionally mirrors the RTL's externally visible semantics
(sliding 4096 ring + 1024-bin histogram, ceil ranks, dual-bank monotonic PL
with frame-boundary bank latch, atomic mailbox + miss accounting). It does NOT
share any RTL code.

Run with the isolated interpreter per the workspace security guidance:
    python3 -I tools/ref_model.py gen ...
"""

from __future__ import annotations

import argparse
import random
import sys
from collections import deque
from pathlib import Path

WIN = 4096
BINS = 1024
CAL_N = 16


def ceil_rank(p_num: int, n: int) -> int:
    """rank = ceil(p_num * n / 100) with p_num in {5, 95}."""
    return (p_num * n + 99) // 100


def pl_interp(x: int, tx, ty, tn: int) -> int:
    """Exact floor piecewise-linear interpolation matching cal_pl_table.v."""
    if tn <= 1:
        return ty[0]
    x0, x1 = tx[0], tx[tn - 1]
    if x <= x0:
        return ty[0]
    if x >= x1:
        return ty[tn - 1]
    for k in range(tn - 1):
        if k < tn - 1 and tx[k] <= x < tx[k + 1]:
            dy = ty[k + 1] - ty[k]
            dx = x - tx[k]
            sx = tx[k + 1] - tx[k]
            return ty[k] + (dy * dx) // sx
    return ty[tn - 1]


class Golden:
    """Transaction-accurate model of the DUT's published behaviour."""

    def __init__(self) -> None:
        # Sliding window ring (oldest at left) and live histogram.
        self.ring = deque()
        self.hist = [0] * BINS
        self.samp_total = 0
        self.frame_end_cnt = 0
        self.pub_cnt = 0
        self.miss_cnt = 0

        # Calibration banks: tx/ty per bank, valid count per bank.
        self.tx = [[0] * CAL_N for _ in range(2)]
        self.ty = [[0] * CAL_N for _ in range(2)]
        self.tn = [2, 2]
        for b in range(2):
            self.tx[b][0] = 0
            self.ty[b][0] = 0
            self.tx[b][1] = 1023
            self.ty[b][1] = 10000
        self.active_bank = 0
        self.cal_valid = True
        self.cal_version = 0
        self.mono_err = False

        # Atomic mailbox.
        self.mail_frame = 0
        self.mail_n = 0
        self.mail_p5 = 0
        self.mail_p95 = 0
        self.mail_p5h = 0
        self.mail_p95h = 0
        self.mail_has = False
        self.mail_no = False
        self.mail_unread = False

    # -- sample intake (equivalent to the RTL direct/deferred replay result) -
    def sample(self, v: int) -> None:
        v &= 0x3FF
        self.samp_total += 1
        if len(self.ring) == WIN:
            old = self.ring[0]
            self.ring.append(v)
            self.ring.popleft()
            # Exact delta; old == v yields net zero (RTL skips the update).
            self.hist[old] -= 1
            self.hist[v] += 1
        else:
            self.ring.append(v)
            self.hist[v] += 1

    # -- frame publication ----------------------------------------------------
    def frame(self, fid: int):
        """Freeze the current window and commit one atomic snapshot."""
        self.frame_end_cnt += 1
        n = len(self.ring)
        # The bank is latched at the frame boundary: any commit before this
        # frame is visible; commits never overlap a frame in cosim scripts.
        bank = self.active_bank

        if n == 0:
            p5 = p95 = 0
            p5h = p95h = 0
            no, has = True, False
        else:
            k5 = ceil_rank(5, n)
            k95 = ceil_rank(95, n)
            p5 = p95 = None
            acc = 0
            for b in range(BINS):
                c = self.hist[b]
                if p5 is None and acc < k5 and acc + c >= k5:
                    p5 = b
                if p95 is None and acc < k95 and acc + c >= k95:
                    p95 = b
                acc += c
            assert p5 is not None and p95 is not None
            p5h = pl_interp(p5, self.tx[bank], self.ty[bank], self.tn[bank])
            p95h = pl_interp(p95, self.tx[bank], self.ty[bank], self.tn[bank])
            no, has = False, True

        # Atomic mailbox commit; overwriting an unread snapshot counts a miss.
        if self.mail_unread:
            self.miss_cnt += 1
        self.mail_frame = fid & 0xFFFFFFFF
        self.mail_n = n
        self.mail_p5 = p5
        self.mail_p95 = p95
        self.mail_p5h = p5h
        self.mail_p95h = p95h
        self.mail_no = no
        self.mail_has = has
        self.mail_unread = True
        self.pub_cnt += 1

        return (fid, n, p5, p95, p5h, p95h, self.miss_cnt)

    # -- bus writes -----------------------------------------------------------
    def write(self, addr: int, data: int) -> None:
        addr &= 0xFF
        data &= 0xFFFFFFFF
        if 0x10 <= addr <= 0x1F:
            idx = addr & 0x0F
            if idx < CAL_N:
                b = 1 - self.active_bank
                self.tx[b][idx] = data & 0x3FF
                self.ty[b][idx] = (data >> 16) & 0xFFFF
        elif addr == 0x0C:
            # Any write to 0x0C is the commit strobe; wdata[4:0] = n.
            n = data & 0x1F
            b = 1 - self.active_bank
            ok = 1 <= n <= CAL_N
            if ok:
                for i in range(n - 1):
                    if self.tx[b][i] >= self.tx[b][i + 1]:
                        ok = False
                    if self.ty[b][i] > self.ty[b][i + 1]:
                        ok = False
            if ok:
                self.tn[b] = n
                self.active_bank = b
                self.cal_valid = True
                self.cal_version += 1
                self.mono_err = False
            else:
                self.mono_err = True
        elif addr == 0x0D:
            if data & 0x1:
                self.mail_unread = False
        # 0x0E clears fifo_ovf; cosim never overflows.

    # -- bus reads (registered mux; 0x02 consumes) ----------------------------
    def read(self, addr: int) -> int:
        addr &= 0xFF
        if addr == 0x01:
            v = 0
            if False:  # fifo_ovf never set in these sequential vectors
                v |= 1 << 7
            if self.mono_err:
                v |= 1 << 6
            if self.cal_valid:
                v |= 1 << 5
            if self.active_bank:
                v |= 1 << 4
            if self.mail_no:
                v |= 1 << 3
            if self.mail_unread:
                v |= 1 << 2
            # busy is 0: the executor only reads between completed frames.
            if self.mail_has:
                v |= 1 << 0
            return v
        if addr == 0x02:
            self.mail_unread = False
            return self.mail_frame
        if addr == 0x03:
            return self.mail_n
        if addr == 0x04:
            return ((self.mail_p95 & 0x3FF) << 16) | (self.mail_p5 & 0x3FF)
        if addr == 0x05:
            return ((self.mail_p95h & 0xFFFF) << 16) | (self.mail_p5h & 0xFFFF)
        if addr == 0x06:
            return self.miss_cnt
        if addr == 0x07:
            return self.pub_cnt
        if addr == 0x08:
            return self.samp_total
        if addr == 0x09:
            return len(self.ring)
        if addr == 0x0A:
            return self.frame_end_cnt
        if addr == 0x0B:
            return self.cal_version
        if addr == 0x0E:
            return 0
        if 0x10 <= addr <= 0x1F:
            idx = addr & 0x0F
            return ((self.ty[self.active_bank][idx] & 0xFFFF) << 16) | \
                   (self.tx[self.active_bank][idx] & 0x3FF)
        return 0


class ScriptBuilder:
    """Emits command lines while driving the golden model."""

    def __init__(self, cmd_path: Path, exp_path: Path, seed: int) -> None:
        self.cmd = cmd_path.open("w", encoding="ascii")
        self.exp = exp_path.open("w", encoding="ascii")
        self.g = Golden()
        self.rng = random.Random(seed * 7919 + 17)
        self.seed_shift = seed
        self.ncmd = 0

    def close(self) -> None:
        self.cmd.close()
        self.exp.close()

    def _cmd(self, line: str) -> None:
        self.cmd.write(line + "\n")
        self.ncmd += 1

    def sample(self, v: int, gap: int = 1) -> None:
        self.g.sample(v)
        self._cmd(f"S {v & 0x3FF} {gap}")

    def frame(self, fid: int) -> None:
        pub = self.g.frame(fid)
        self._cmd(f"F {fid & 0xFFFFFFFF}")
        self.exp.write("PUB %d %d %d %d %d %d %d\n" % pub)

    def read(self, addr: int) -> None:
        data = self.g.read(addr) & 0xFFFFFFFF
        self._cmd(f"R {addr}")
        self.exp.write(f"RD {addr} {data:08x}\n")

    def write(self, addr: int, data: int) -> None:
        self.g.write(addr, data)
        self._cmd(f"W {addr} {data & 0xFFFFFFFF}")

    def pause(self, level: int) -> None:
        self._cmd(f"P {level & 1}")

    def wait(self, n: int) -> None:
        self._cmd(f"T {n}")

    def uniform(self, n: int, v: int) -> None:
        for _ in range(n):
            self.sample(v)

    # -- the actual scenario vector ------------------------------------------
    def build(self) -> None:
        g = self.g

        # ---- Edge block: empty frame, unfilled n=7, full identical, ----------
        # ---- same-bucket enter/leave + different-bucket control --------------
        self.frame(1)                         # n=0 marker
        self.read(0x02)                       # consume F1 -> RD 2 00000001
        self.read(0x01)                       # status 0x28
        self.read(0x07)                       # pub=1

        for v in (110, 220, 330, 440, 550, 660, 770):
            self.sample(v)
        self.frame(2)                         # n=7 ranks 110/770
        self.read(0x04)                       # 0302006e
        self.read(0x02)                       # consume F2

        self.uniform(WIN, 1023)               # whole window identical
        self.frame(3)                         # 1023/1023 -> 10000
        self.read(0x05)                       # 27102710
        self.read(0x02)                       # consume F3

        # W4 = [500 once, 700 x 4095]
        self.sample(500)
        self.uniform(WIN - 1, 700)
        self.frame(4)                         # 700/700; F4 left unread
        self.read(0x06)                       # miss still 0
        self.read(0x01)                       # status 0x25 (unread+has+valid)

        self.sample(500)                      # 500 enters, oldest 500 leaves
        self.frame(5)                         # unchanged 700/700; miss=1

        self.sample(800)                      # 800 enters, 700 leaves
        self.frame(6)                         # still 700/700; miss=2
        self.read(0x02)                       # consume F6 -> id 6
        self.read(0x08)                       # samp_total = 8201
        self.read(0x0A)                       # frame_end = 6
        self.read(0x09)                       # live_n = 4096

        # ---- Randomized windows against the independent model ---------------
        rounds = 2 + self.rng.randrange(3)     # 2..4
        lengths = [0, 1, 2, 5, 17, 64, 300, 1024]
        for r in range(rounds):
            L = lengths[self.rng.randrange(len(lengths))]
            for _ in range(L):
                self.sample(self.rng.randrange(BINS))
            fid = 100 + r
            self.frame(fid)
            self.read(0x06)                   # miss count after this frame
            self.read(0x01)                   # status incl. unread bit
            if r % 2 == 0:
                self.read(0x02)               # consume every other frame

        # One fully random 4096-sample window (dense histogram exercise).
        for _ in range(WIN):
            self.sample(self.rng.randrange(BINS))
        self.frame(900 + (self.seed_shift % 100))
        self.read(0x04)
        self.read(0x02)

        # ---- Calibration hot-update / PL block ------------------------------
        # T2 = (0,0)-(1023,20000), commit n=2 (write to 0x0C is the strobe).
        self.write(0x10, 0x00000000)
        self.write(0x11, (20000 << 16) | 1023)
        self.write(0x0C, 2)
        self.read(0x0B)                       # version 1
        self.read(0x01)                       # 0x31 (active+valid+has)
        self.read(0x11)                       # 4e2003ff
        self.uniform(WIN, 512)
        self.frame(500)                       # T2: 512 -> 10009
        self.read(0x02)                       # consume F500

        # T3 = (0,0)-(1023,30000)
        self.write(0x10, 0x00000000)
        self.write(0x11, (30000 << 16) | 1023)
        self.write(0x0C, 2)
        self.read(0x0B)                       # version 2
        self.uniform(WIN, 512)
        self.frame(501)                       # T3: 512 -> 15014
        self.read(0x02)

        # Rejected non-monotonic table (y decreases).
        self.write(0x10, (5000 << 16) | 0)
        self.write(0x11, (1000 << 16) | 1023)
        self.write(0x0C, 2)
        self.read(0x0B)                       # version still 2
        self.read(0x01)                       # 0x61 mono+valid+has
        self.read(0x11)                       # active T3: 753003ff

        # T4 = 3-point PL (0,0)-(512,1000)-(1023,10000)
        self.write(0x10, 0x00000000)
        self.write(0x11, (1000 << 16) | 512)
        self.write(0x12, (10000 << 16) | 1023)
        self.write(0x0C, 3)
        self.read(0x0B)                       # version 3
        self.read(0x01)                       # 0x31
        self.read(0x11)                       # 03e80200
        self.read(0x12)                       # 271003ff
        self.uniform(WIN, 256)
        self.frame(502)                       # x=256 -> 500
        self.read(0x02)
        self.uniform(WIN, 768)
        self.frame(503)                       # x=768 -> 5508
        self.read(0x02)

        # Final accounting snapshot.
        self.read(0x06)
        self.read(0x07)
        self.read(0x08)
        self.read(0x0A)
        self.wait(4)


def cmd_gen(args) -> int:
    cmd_path = Path(args.cmd)
    exp_path = Path(args.exp)
    cmd_path.parent.mkdir(parents=True, exist_ok=True)
    exp_path.parent.mkdir(parents=True, exist_ok=True)
    b = ScriptBuilder(cmd_path, exp_path, args.seed)
    b.seed_shift = args.seed
    b.build()
    b.close()
    print(f"gen seed={args.seed}: {b.ncmd} commands -> {cmd_path}")
    return 0


def cmd_cmp(args) -> int:
    exp = Path(args.exp).read_text(encoding="ascii").splitlines()
    act = Path(args.act).read_text(encoding="ascii").splitlines()
    exp = [ln.rstrip() for ln in exp if ln.strip()]
    act = [ln.rstrip() for ln in act if ln.strip()]
    n = max(len(exp), len(act))
    mismatches = 0
    for i in range(n):
        e = exp[i] if i < len(exp) else "<missing>"
        a = act[i] if i < len(act) else "<missing>"
        if e != a:
            mismatches += 1
            if mismatches <= 20:
                print(f"LINE {i + 1} MISMATCH\n  exp: {e}\n  act: {a}")
    pub_e = sum(1 for ln in exp if ln.startswith("PUB "))
    pub_a = sum(1 for ln in act if ln.startswith("PUB "))
    rd_e = sum(1 for ln in exp if ln.startswith("RD "))
    rd_a = sum(1 for ln in act if ln.startswith("RD "))
    print(f"compare: {len(exp)} expected lines ({pub_e} PUB, {rd_e} RD), "
          f"{len(act)} actual lines ({pub_a} PUB, {rd_a} RD), "
          f"mismatches={mismatches}")
    if mismatches:
        print("COSIM_MISMATCH")
        return 1
    print("COSIM_MATCH")
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    sub = ap.add_subparsers(dest="mode", required=True)

    g = sub.add_parser("gen", help="generate vector + expected log")
    g.add_argument("--seed", type=int, required=True)
    g.add_argument("--cmd", required=True)
    g.add_argument("--exp", required=True)
    g.set_defaults(func=cmd_gen)

    c = sub.add_parser("cmp", help="compare expected vs actual logs")
    c.add_argument("--exp", required=True)
    c.add_argument("--act", required=True)
    c.set_defaults(func=cmd_cmp)

    args = ap.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
