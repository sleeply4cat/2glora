from itertools import product
from concurrent.futures import ThreadPoolExecutor
import os
import random
import subprocess
import sys
from pathlib import Path
from functools import partial

B = Path(os.environ["AIR14_OUT"])


def run(rows, noisy, tx=False):
    raw = "".join(" ".join(map(str, r)) + "\n" for r in rows)
    result = subprocess.run(
        [B / ("rx-" + str(rows[0][0]))] + (["noise"] if noisy else ["tx-segments"] if tx else []),
        input=raw,
        text=True,
        stdout=subprocess.PIPE,
        check=True,
    )
    lines = result.stdout.splitlines()
    if len(lines) != len(rows):
        raise RuntimeError(f"Expected {len(rows)} results, got {len(lines)}")
    for row, line in zip(rows, lines):
        fields = line.split()
        if len(fields) != 21 or tuple(map(int, fields[:6])) != row[:6]:
            raise RuntimeError(f"Unexpected result for {row}: {line}")
    return result.stdout


if __name__ == "__main__":
    jobs = []
    mode = sys.argv[1]
    seed_arg = os.environ.get("AIR14_SEED")
    root_seed = 80713159 if seed_arg is None else int(seed_arg)
    rng = random.Random(root_seed)
    preambles = tuple(map(int, sys.argv[2:]))
    if not preambles or len(set(preambles)) != len(preambles):
        raise ValueError("Expected distinct preamble lengths")
    lengths = {
        "holdout": [],
        "coherent-drift": [],
        "sync-edge": [],
        "sic-residual": [],
        "pilot": [1, 2, 6, 24, 33, 64, 128, 160, 192, 224, 255],
        "full": range(1, 256),
        "tx-segments": range(1, 256),
        "noisy-lengths": range(1, 256),
        "offsets": range(1, 256),
        "noise": [1, 24, 33, 64, 96, 160, 224, 255],
        "edge": [1, 6, 24, 48, 96, 160, 255],
    }[mode]
    if mode == "coherent-drift" and 32 in preambles:
        # Independent carrier and sampling errors across the old 64-byte
        # boundary. Keep the seed fixed to reproduce the 66-byte SIC case.
        drift = random.Random(7683421)
        rows = [(7, bw, cr, 32, n, drift.randrange(1, 1 << 31),
                 drift.uniform(-.04, .04), ppm)
                for n, cr, bw, ppm in product(range(1, 256), range(1, 5),
                                              [62500, 125000, 203125], [-42, 42])]
        jobs.extend(rows[i:i + 12] for i in range(0, len(rows), 12))
    for sf, b, cr, pr in product(
        [6, 7, 8], [62500, 125000, 203125], range(1, 5), preambles
    ):
        if mode == "tx-segments" and pr != 32:
            continue
        rows = []
        if mode == "sic-residual" and (sf, b, cr, pr) == (7, 203125, 4, 32):
            # A fractional start used to leave enough energy for a
            # second CRC-valid but corrupted delivery after subtraction.
            rows.append((sf, b, cr, pr, 128, 762171205, 0, 0))
        if mode == "sic-residual" and (sf, b, cr, pr) == (7, 62500, 2, 32):
            # Residual quarter-symbol alias at a 33-chip offset.
            rows.append((sf, b, cr, pr, 231, 3772316678, .16485511851994483, -3.538726349782058))
        if mode == "sync-edge" and sf == 6 and b == 62500:
            # Keep exact noise, timing and payload for the narrow
            # sync failures. Each row is CR index, preamble, length,
            # payload seed, carrier/BW and clock error in ppm.
            cases = [
                (1, 4, 6, 3374923876, -0.256, -0.5532800219539524),
                (3, 4, 3, 4200229510, 0.256, -7.300716969939689),
                (3, 8, 186, 283572383, -0.256, -4.80886189622548),
                (4, 4, 208, 3716466312, 0.256, 1.7769017722569789),
                (1, 32, 246, 2141169218, -0.256, 2.9828925761315297),
                (2, 4, 159, 3161757410, -0.256, 7.9514352808971775),
                (2, 8, 169, 3992187328, -0.256, 2.6676210721823352),
            ]
            rows.extend((sf, b, *case) for case in cases if case[:2] == (cr, pr))
        if mode == "holdout":
            # New bytes, timing, noise and independent carrier/clock errors.
            for n in [
                rng.randint(1, 63),
                rng.randint(64, 159),
                rng.randint(160, 254),
                255,
            ]:
                for sign in (-1, 1):
                    rows.append(
                        (
                            sf,
                            b,
                            cr,
                            pr,
                            n,
                            rng.randrange(1, 2**32),
                            sign * rng.uniform(0, 12000) / b,
                            rng.uniform(-8, 8),
                        )
                    )
        for n in lengths:
            if mode == "noisy-lengths":
                # Repeat all lengths with a different payload and noise
                # realization, including signed offsets at the channel edge.
                sign = -1 if (n + cr) % 2 else 1
                rows.append(
                    (
                        sf,
                        b,
                        cr,
                        pr,
                        n,
                        rng.randrange(1, 2**32),
                        sign * 16000 / b,
                        rng.uniform(-8, 8),
                    )
                )
                continue
            if mode == "offsets":
                rows.append(
                    (
                        sf,
                        b,
                        cr,
                        pr,
                        n,
                        rng.randrange(1, 2**32),
                        rng.uniform(-16000, 16000) / b,
                        rng.uniform(-8, 8),
                    )
                )
                continue
            seed = (9320000 + sf * 100000 + cr * 1000 + n
                    if seed_arg is None else rng.randrange(1, 2**32))
            for sign in ([-1, 1] if mode in ("edge", "noise") else [0]):
                rows.append((sf, b, cr, pr, n, seed, sign * 16000 / b, sign * 8))
        jobs.extend(rows[i : i + 12] for i in range(0, len(rows), 12))
    if not jobs:
        raise ValueError("No matching test cases")
    with ThreadPoolExecutor(10) as pool:
        failures = total = 0
        process = partial(run, tx=mode == "tx-segments", noisy=mode in ("noise", "holdout", "noisy-lengths", "sync-edge"))
        for out in pool.map(process, jobs):
            print(out, end="", flush=True)
            for line in out.splitlines():
                fields = line.split()
                total += 1
                if (
                    fields[17] != "1"
                    or fields[8:13] != ["1", "0", "0", "0", "0"]
                    or (
                        fields[0] == "7"
                        and fields[3] == "32"
                        and fields[18:21] != ["1", "1", "0"]
                    )
                ):
                    failures += 1
                    print("FAIL", line, file=sys.stderr)
        print(f"{total-failures}/{total} passed", file=sys.stderr)
        sys.exit(int(failures != 0))
