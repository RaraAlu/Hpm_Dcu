"""Run the listen-only PREOP ACK1 memory replay. No OP/ROS/shot entry point."""
import argparse
import fcntl
import json
from pathlib import Path
import statistics
import struct
import tempfile

import board_once as board


def words(run, name):
    data = (run / (name + ".bin")).read_bytes()
    return struct.unpack(f"<{len(data)//4}I", data)


def summarize(run):
    preop = board.preop_results(run)
    hz = preop["cpu_hz"]
    done, icache, *rows = words(run, "ack1_replay")
    board.require(done == icache == 1, "incomplete replay or I-cache off")
    n, *events = words(run, "ack1_irq")
    board.require(n <= 128, "IRQ trace overflow")
    samples, decoded = [], {}
    for i in range(16):
        ident, begin, end, retired, valid, pos, vel, cur = rows[i*8:i*8+8]
        pair = i//2
        board.require(ident == 1 + ((i%2) ^ ((pair ^ (pair >> 1)) & 1)) and valid,
                      "unexpected order or unsuccessful decode")
        value = (valid, pos, vel, cur)
        board.require(decoded.setdefault(ident, value) == value, "inconsistent feedback for the same bytes")
        cycles = (end-begin) & board.MASK32
        board.require(0 < cycles < hz//100 and retired, "invalid counters")
        spans = []
        for k in range(n):
            source, a, b = events[3*k:3*k+3]
            board.require(source < len(board.IRQ_NAMES), "bad interrupt source")
            start = ((a-begin+2**31) & board.MASK32)-2**31
            stop = start + ((b-a) & board.MASK32)
            if min(cycles, stop) > max(0, start):
                spans.append((max(0, start), min(cycles, stop)))
        covered = cursor = 0
        for a, b in sorted(spans):
            covered += max(0, b-max(a, cursor))
            cursor = max(cursor, b)
        samples.append(dict(pair=pair+1, position=i%2+1, can_id=ident, cycles=cycles, retired=retired,
                            irq_cycles=covered, wall_us=cycles*1e6/hz, irq_us=covered*1e6/hz,
                            outside_irq_us=(cycles-covered)*1e6/hz))
    board.require(decoded[1] != decoded[2], "samples did not give distinct feedback")
    groups = []
    for ident in (1, 2):
        for order in (1, 2):
            data = [m for m in samples if (m["can_id"], m["position"]) == (ident, order)]
            groups.append(dict(can_id=ident, position=order, count=len(data),
                               **{key: statistics.median(m[key] for m in data)
                                  for key in ("cycles", "retired", "wall_us", "irq_us", "outside_irq_us")}))
    regs = {bus: [words(run, f"can{bus}_{r}")[0] for r in ("cccr","txbrp","txbto")] for bus in (1,2,3)}
    board.require(all(c & 0x20 and not (p or t) for c,p,t in regs.values()), "MCAN not silent")
    stamps = {key: words(run,key)[0] for key in ("batch_return_us","owners_bound_us")}
    board.require(not any(stamps.values()), "unexpected batch in PREOP")
    return dict(cpu_hz=hz, sample_source="wg3-mit-only-xTDRzSZZ, command 1793, CAN1 RX ring",
                regs_cccr_txbrp_txbto=regs, batch_stamps=stamps, medians=groups, samples=samples)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--rk", required=True)
    parser.add_argument("--rk-repo", required=True)
    parser.add_argument("--confirm-isolated", action="store_true", required=True)
    args = parser.parse_args()
    args.preset, args.flash, args.ros_domain = "hpm-preop-ack1", True, 74
    args.board = board.ROOT / "scripts/cfg/board.local.json"
    target = board.ROOT / "artifacts/target"
    build = board.ROOT / "build" / args.preset
    elf = build / "output/dcu.elf"
    manifest = {f: board.sha(build / "firmware/profile-contract/protocol/ethercat" / f)
                for f in board.CONTRACT_FILES}
    names = {k: board.PROFILE_DUMPS[k] for k in ("batch_return_us","owners_bound_us","preop_profile")}
    symbols = board.locate_symbols(elf, {**names, "ack1_replay": ("_ZL11ack1_replay",520),
                                        "ack1_irq": ("ack1_irq",1540)})
    for bus in (1,2,3):
        base = 0xf0300000 + bus*0x4000
        for key, offset in (("cccr",0x18),("txbrp",0xcc),("txbto",0xd8)):
            symbols[f"can{bus}_{key}"] = (base+offset,4)
    with (target / ".dcu-board-one-shot.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        run = Path(tempfile.mkdtemp(prefix="preop-ack1-", dir=target))
        print("Evidence:", run, flush=True)
        (run/"contract.sha256.json").write_text(json.dumps(manifest, indent=2))
        board.require(board.remote(args, run/"preflight.log","check",manifest,30) == 0, "preflight failed")
        with board.protected_server(args, run, board.sha(elf)) as image:
            board.require(board.gdb(image, run/"boot.log", [
                "monitor hpm5e00.cpu0 configure -event gdb-attach {halt}",
                "monitor hpm5e00.cpu0 configure -event gdb-detach {}",
                "monitor reset run"]) == 0, "boot failed")
            board.require(board.remote(args, run/"mapping.log","map",manifest,90) == 0, "PREOP mapping failed")
            board.snapshot(image, symbols, run)
        board.require(board.remote(args, run/"final-state.log","state",manifest,30) == 0, "not Idle/PREOP")
        result = summarize(run)
        (run/"comparison.json").write_text(json.dumps(result, indent=2)+"\n")
        print("PREOP replay verified:", run/"comparison.json")


if __name__ == "__main__":
    main()
