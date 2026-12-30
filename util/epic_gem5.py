"""Run NFP workers on gem5 and check their final SLM contents."""

import argparse
import concurrent.futures
import csv
import filecmp
import json
import os
import subprocess
from pathlib import Path

from epic import (
    RUNTIME_DIR,
    RUNTIME_INCLUDE,
    _abi,
)
from epic.driver import machine
from epic.driver.compilation import PROGRAM_FILE
from epic.driver.toolchain import CROSS_GCC_PREFIX
from epic.errors import EpicError

GEM5_ROOT = Path(__file__).resolve().parents[1]
GEM5 = GEM5_ROOT / "build/RISCV/gem5.opt"
NFP = RUNTIME_DIR / "nfp"
CACHE_LINE = 64
NFP_LOCAL_BASE = 0x80000000
IMAGE_ROOM_BYTES = 65536


GEM5_EVENTS = {
    _abi.REPLAY_SENSE: "sense_call",
    _abi.REPLAY_READ: "read",
    _abi.REPLAY_WAIT_READ: "wait_read",
    _abi.REPLAY_DMA_ARGS: "dma_in",
    _abi.REPLAY_DMA_IN: "dma_in",
    _abi.REPLAY_DMA_OUT: "dma_out",
    _abi.REPLAY_WAIT_DMA: "wait_dma",
    _abi.REPLAY_END: "done",
}


def compute_times(ops, events):
    rows = (row for row in events if row["kind"] in GEM5_EVENTS.values())
    times = []
    for i, op in enumerate(ops):
        row = next(rows, None)
        if row is None:
            raise EpicError(f"gem5 issued {i} calls, recorded {len(ops)}")
        expected = GEM5_EVENTS[op["kind"]]
        if row["kind"] != expected:
            raise EpicError(
                f"gem5 call {i} is {row['kind']}, recorded {expected}"
            )
        if (
            expected in ("wait_dma", "wait_read")
            and int(row["wait_offset"]) != op["offset"]
        ):
            raise EpicError(
                f"gem5 call {i} waits for a different {expected} token"
            )
        times.append(float(row["compute_ns"]))
    extra = sum(1 for _ in rows)
    if extra:
        raise EpicError(
            f"gem5 issued {len(ops) + extra} calls, recorded {len(ops)}"
        )
    return times


def gem5_params(resources):
    unit = next(
        (u for u in resources.by_name.values() if u.kind == "nfp"), None
    )
    if not unit or not unit.direct_flash or not unit.target:
        raise RuntimeError("gem5 needs an NFP target with direct flash access")
    rows = resources.rows[unit.kind]
    local, engine = rows["local_memory"], rows["transfer_engine"]
    dies, bus = resources.machine["dies"], resources.machine["bus"]
    return {
        "unit": unit.name,
        "target": vars(unit.target),
        "nfp_local_bytes": local["capacity"] + IMAGE_ROOM_BYTES,
        "nfp_local_bandwidth": local["rate"],
        "dies": dies["servers"],
        "page_bytes": resources.page_bytes,
        "read_latency": dies["fixed"],
        "bus_rate": bus["rate"],
        "command_overhead": bus["fixed"],
        "dma_overhead": engine["fixed"],
        "descriptors": engine["servers"] + engine["queue"],
        "slm_rate": resources.machine["slm_port"]["rate"],
        "channels": dies["rows"],
        "timing_version": _abi.EPIC_TIMING_VERSION,
    }


def build(image, params, out, defines=()):
    out.mkdir(parents=True, exist_ok=True)
    gcc = CROSS_GCC_PREFIX / "bin/riscv64-unknown-elf-gcc"
    target = params["target"]

    link = out / "link.ld"
    link.write_text(
        (NFP / "link.ld.in")
        .read_text()
        .replace("@NFP_LOCAL_BASE@", hex(NFP_LOCAL_BASE))
        .replace("@NFP_LOCAL_BYTES@", str(params["nfp_local_bytes"]))
    )
    elf = out / "worker.elf"
    subprocess.run(
        [
            gcc,
            f"-march={target['isa']}",
            f"-mabi={target['abi']}",
            "-mcmodel=medany",
            "-O2",
            "-ffreestanding",
            "-fno-builtin",
            "-fno-tree-loop-distribute-patterns",
            f"-I{RUNTIME_INCLUDE}",
            f"-I{NFP}",
            f"-DEPIC_NFP_PAGE_BYTES={params['page_bytes']}",
            f"-DEPIC_NFP_DIES={params['dies']}",
            *defines,
            "-nostdlib",
            "-nostartfiles",
            "-static",
            f"-T{link}",
            "-Wl,--gc-sections",
            NFP / "start.S",
            NFP / "worker_rt.c",
            NFP / "memory.c",
            image,
            "-lgcc",
            "-o",
            elf,
        ],
        check=True,
    )
    return elf


def load_launch(dump, number):
    path = dump / f"launch-{number}.bin"
    with path.open("rb") as file:
        launch = json.loads(file.readline())
        data = memoryview(file.read())
    blocks = launch.pop("blocks")
    size = sum(length for _, length in blocks)
    if not blocks or 2 * size != len(data):
        raise RuntimeError(f"invalid SLM snapshots in {path}")
    launch["args"], launch["args_bytes"] = blocks[0]
    images = []
    offset = 0
    for addr, length in blocks:
        end = offset + length
        images.append(
            (addr, data[offset:end], data[size + offset : size + end])
        )
        offset = end
    return launch, images


def slm_regions(blocks):
    regions = []
    for addr, initial, expected in sorted(blocks, key=lambda block: block[0]):
        start = addr // CACHE_LINE * CACHE_LINE
        end = -(-(addr + len(initial)) // CACHE_LINE) * CACHE_LINE
        if not regions or start > regions[-1][0] + len(regions[-1][1]):
            regions.append((start, bytearray(), bytearray()))
        base, src, dst = regions[-1]
        padding = bytes(max(0, end - base - len(src)))
        src.extend(padding)
        dst.extend(padding)
        offset = addr - base
        src[offset : offset + len(initial)] = initial
        dst[offset : offset + len(expected)] = expected
    return regions


def simulate(
    gem5, out, elf, cpu, params, regions, launch, flash, *, stats=None
):
    setup = {
        "elf": str(elf),
        "cpu": cpu,
        "params": params,
        "nfp_local_base": NFP_LOCAL_BASE,
        "regions": regions,
        "launch": launch,
        "flash": flash,
    }
    path = out / "setup.json"
    path.write_text(json.dumps(setup) + "\n")
    m5out = out / "m5out"
    options = [f"--stats-file=json://{stats}"] if stats else []
    with (out / "gem5.out").open("w") as log:
        subprocess.run(
            [
                gem5,
                "-d",
                m5out,
                "--listener-mode=off",
                *options,
                GEM5_ROOT / "configs/nfp_worker.py",
                path,
            ],
            env=dict(os.environ, PYTHONPATH=""),
            stdout=log,
            stderr=subprocess.STDOUT,
            check=True,
        )
    return m5out


def read_events(path):
    with path.open() as events:
        yield from csv.DictReader(events)


def probe_args(description):
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument("setup", type=Path, help="Worker setup.json")
    parser.add_argument("out", type=Path)
    parser.add_argument("--gem5", type=Path, default=GEM5)
    args = parser.parse_args()
    setup = json.loads(args.setup.read_text())
    return setup["params"], args.out.resolve(), args.gem5


def run_probe(source, params, out, gem5, slm, *, pages=1, mapping="rotate"):
    base = 0x100000000
    elf = build(source, params, out, [f"-DSLM_BASE={base:#x}"])
    (out / "slm.bin").write_bytes(slm)
    (out / "flash.img").write_bytes(bytes(pages * params["page_bytes"]))
    regions = [
        {"start": base, "bytes": len(slm), "image": str(out / "slm.bin")}
    ]
    flash = {
        "image": str(out / "flash.img"),
        "ppa_base": 0,
        "mapping": mapping,
    }
    launch = {"kernel_index": 0, "worker": 0, "args": 0, "args_bytes": 0}
    return simulate(
        gem5,
        out,
        elf,
        "minor",
        params,
        regions,
        launch,
        flash,
        stats=out / "stats.json",
    )


def run_worker(gem5, dump, number, elf, params, out, *, cpu="minor", runs=1):
    launch, blocks = load_launch(dump, number)
    out.mkdir(parents=True, exist_ok=True)
    images = slm_regions(blocks)
    regions = []
    for i, (start, image, _) in enumerate(images):
        path = out / f"slm-{i}.bin"
        path.write_bytes(image)
        regions.append(
            {"start": start, "bytes": len(image), "image": str(path)}
        )
    flash = {
        "image": str(dump / "flash.img"),
        "ppa_base": launch.pop("ppa_base"),
        "mapping": launch.pop("mapping"),
    }
    expected = b"".join(dst for _, _, dst in images)
    trace = out / "worker-events.csv"
    for i in range(runs):
        result = simulate(gem5, out, elf, cpu, params, regions, launch, flash)
        actual = (result / "slm-final.bin").read_bytes()
        if len(actual) != len(expected):
            raise RuntimeError(
                f"worker: expected {len(expected)} SLM bytes, "
                f"got {len(actual)} in {out}"
            )
        if actual != expected:
            first = next(
                j for j, (a, b) in enumerate(zip(actual, expected)) if a != b
            )
            raise RuntimeError(
                f"worker: launch {number} differs at SLM byte {first} in {out}"
            )
        events = result / "worker-events.csv"
        if i and not filecmp.cmp(trace, events, shallow=False):
            raise RuntimeError(
                f"worker: launch {number} produced different traces in {out}"
            )
        events.replace(trace)
    return trace


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("launches", type=int, nargs="+")
    parser.add_argument(
        "--compile", dest="compile_dir", type=Path, required=True
    )
    parser.add_argument(
        "--model",
        type=Path,
        help="Check the compiled flash geometry against this model",
    )
    for name in ("dump", "out"):
        parser.add_argument(f"--{name}", type=Path, required=True)
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("--gem5", type=Path, default=GEM5)
    parser.add_argument(
        "--cpu", default="minor", choices=("minor", "o3", "atomic")
    )
    parser.add_argument("--runs", type=int, default=1)
    args = parser.parse_args()
    if args.runs < 1 or args.jobs < 1:
        parser.error("--runs and --jobs must be positive")
    resources = machine.compiled_resources(args.compile_dir)
    if args.model:
        requested = machine.resources_for(args.model)
        if (
            resources.geometry != requested.geometry
            or resources.page_bytes != requested.page_bytes
        ):
            parser.error(
                "flash geometry differs from the compiled resource listing"
            )
    images = json.loads((args.compile_dir / PROGRAM_FILE).read_text())[
        "images"
    ]
    worker = prepare_worker(
        resources,
        {unit: args.compile_dir / path for unit, path in images.items()},
        args.out,
    )
    run_launches(
        worker,
        args.dump,
        args.out,
        args.launches,
        jobs=args.jobs,
        gem5=args.gem5,
        cpu=args.cpu,
        runs=args.runs,
    )


def prepare_worker(resources, images, out):
    params = gem5_params(resources)
    return (
        build(images[params["unit"]], params, out.resolve() / "worker"),
        params,
    )


def run_launches(worker, dump, out, launches, *, jobs=4, gem5=GEM5, **options):
    elf, params = worker
    out = out.resolve()
    dump = dump.resolve()
    with concurrent.futures.ThreadPoolExecutor(jobs) as pool:
        checks = {
            n: pool.submit(
                run_worker, gem5, dump, n, elf, params, out / str(n), **options
            )
            for n in dict.fromkeys(launches)
        }
        return {n: check.result() for n, check in checks.items()}


if __name__ == "__main__":
    main()
