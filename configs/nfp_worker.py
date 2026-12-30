"""A bare-metal NFP worker uses local memory and MMIO without a board."""

import json
import sys

import m5
from m5.objects import *
from m5.objects.BaseMinorCPU import minorMakeOpClassSet

from gem5.components.cachehierarchies.classic.caches.l1icache import L1ICache

REGS_BASE = 0x10000000
WORKER_CTL_BASE = REGS_BASE
SLM_DMA_BASE = REGS_BASE + 0x1000
FLASH_BASE = REGS_BASE + 0x2000
REGS_BYTES = 0x3000

with open(sys.argv[1]) as file:
    setup = json.load(file)
params = setup["params"]
# The crossbar adds 1 ps. Keep local and MMIO latency at one cycle.
LOCAL_LATENCY = "1.249ns"

system = System()
system.clk_domain = SrcClockDomain(
    clock="800MHz", voltage_domain=VoltageDomain()
)
# Atomic runs check functional output without caches or timing.
atomic = setup["cpu"] == "atomic"
system.mem_mode = "atomic" if atomic else "timing"

local = AddrRange(
    start=setup["nfp_local_base"], size=params["nfp_local_bytes"]
)
regions = [
    AddrRange(start=r["start"], size=r["bytes"]) for r in setup["regions"]
]
for region in regions:
    if region.start < local.end and local.start < region.end:
        raise ValueError(f"SLM at {int(region.start):#x} overlaps nfp_local")
system.mem_ranges = [local]

system.membus = SystemXBar(
    width=64,
    frontend_latency=0,
    forward_latency=0,
    response_latency=0,
    header_latency=0,
    snoop_filter=NULL if atomic else SnoopFilter(lookup_latency=0),
)
system.system_port = system.membus.cpu_side_ports
# MinorCPU issues loads on the wrong path past a jump; an unmapped address gets
# an error response, which traps only if the load commits.
system.membus.badaddr_responder = BadAddr(warn_access="")
system.membus.default = system.membus.badaddr_responder.pio

cpu = {
    "minor": RiscvMinorCPU,
    "o3": RiscvO3CPU,
    "atomic": RiscvAtomicSimpleCPU,
}[setup["cpu"]]()
cpu.createThreads()
cpu.createInterruptController()
cpu.isa[0].vlen = params["target"]["min_vector_bits"]
cpu.mmu.pma_checker.uncacheable = [AddrRange(REGS_BASE, size=REGS_BYTES)]
cpu.dcache_port = system.membus.cpu_side_ports
if atomic:
    cpu.icache_port = system.membus.cpu_side_ports
else:
    cpu.icache = L1ICache(
        size="512B", assoc=2, mshrs=4, writeback_clean=False
    )
    cpu.icache_port = cpu.icache.cpu_side
    cpu.icache.mem_side = system.membus.cpu_side_ports
if setup["cpu"] == "minor":
    # RoundRobin stalls memory accesses behind the oldest waiting load.
    cpu.threadPolicy = "SingleThreaded"
    # The worker uses RISC-V vector segment loads and stores. Keep that
    # extension local to the worker's memory unit.
    memory_ops = MinorDefaultMemFU.opClasses.opClasses
    memory = MinorDefaultMemFU(
        opClasses=minorMakeOpClassSet(
            [
                *(str(op.opClass) for op in memory_ops),
                "SimdUnitStrideSegmentedLoad",
                "SimdUnitStrideSegmentedStore",
                "SimdUnitStrideSegmentedFaultOnlyFirstLoad",
                "SimdStrideSegmentedLoad",
                "SimdStrideSegmentedStore",
            ]
        )
    )
    # Keep vsetvli off the six-cycle vector arithmetic unit.
    cpu.executeFuncUnits = MinorFUPool(
        funcUnits=[
            MinorFU(opClasses=minorMakeOpClassSet(["SimdConfig"]), opLat=1),
            MinorDefaultIntFU(),
            MinorDefaultIntFU(),
            MinorDefaultIntMulFU(),
            MinorDefaultIntDivFU(),
            MinorDefaultFloatSimdFU(),
            MinorDefaultPredFU(),
            memory,
            MinorDefaultMiscFU(),
        ]
    )
system.cpu = cpu

# Use the same whole picoseconds per byte for SimpleMemory and both DMA
# devices. Round down so 64 bytes at 51.2 GB/s fit in one 800 MHz cycle.
bandwidth = params["nfp_local_bandwidth"]
if not 0 < bandwidth <= 1e12:
    raise ValueError("nfp_local_bandwidth must be in (0, 1 TB/s]")
local_rate = f"{1e12 / int(1e12 / bandwidth)}B/s"
system.nfp_local = SimpleMemory(
    range=local,
    latency=LOCAL_LATENCY,
    bandwidth=local_rate,
)
system.nfp_local.port = system.membus.mem_side_ports

system.iobus = IOXBar(width=64)
system.iobus.mem_side_ports = system.membus.cpu_side_ports

launch = setup["launch"]
system.worker_ctl = EpicWorkerCtl(
    pio_addr=WORKER_CTL_BASE,
    pio_latency=LOCAL_LATENCY,
    kernel_index=launch["kernel_index"],
    worker=launch["worker"],
    local_range=local,
    args_addr=launch["args"],
    args_bytes=launch["args_bytes"],
    events_file="worker-events.csv",
    timing_version=params["timing_version"],
)
system.worker_ctl.pio = system.membus.mem_side_ports

system.slm_dma = EpicSlmDma(
    pio_addr=SLM_DMA_BASE,
    regions=regions,
    images=[r["image"] for r in setup["regions"]],
    final_file="slm-final.bin",
    dma_overhead=f"{params['dma_overhead']}s",
    slm_rate=f"{params['slm_rate']}B/s",
    descriptors=params["descriptors"],
)

flash = setup["flash"]
system.flash = EpicFlashChannel(
    pio_addr=FLASH_BASE,
    image_file=flash["image"],
    ppa_base=flash["ppa_base"],
    dies=params["dies"],
    page_bytes=params["page_bytes"],
    read_latency=f"{params['read_latency']}s",
    bus_rate=f"{params['bus_rate']}B/s",
    command_overhead=f"{params['command_overhead']}s",
    mapping=flash["mapping"],
    channels=params["channels"],
)
for device in (system.slm_dma, system.flash):
    device.worker_ctl = system.worker_ctl
    device.pio_latency = LOCAL_LATENCY
    device.local_rate = local_rate
    device.pio = system.membus.mem_side_ports
    device.dma = system.iobus.cpu_side_ports

system.workload = RiscvBareMetal(bootloader=setup["elf"])

root = Root(full_system=True, system=system)
m5.instantiate()
event = m5.simulate()
print(f"exit: {event.getCause()} at {m5.curTick() / 1e3:.3f} ns")
sys.exit(event.getCode())
