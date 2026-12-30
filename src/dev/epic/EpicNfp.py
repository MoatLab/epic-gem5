from m5.objects.Device import BasicPioDevice, DmaDevice
from m5.params import *


class EpicWorkerCtl(BasicPioDevice):
    """Launch registers, completion status and the worker's event trace."""

    type = "EpicWorkerCtl"
    cxx_class = "gem5::EpicWorkerCtl"
    cxx_header = "dev/epic/worker_ctl.hh"

    kernel_index = Param.UInt64(
        "LAUNCH_KERNEL: index into the image's entry table"
    )
    local_range = Param.AddrRange("local memory accessible to both engines")
    worker = Param.UInt64("LAUNCH_WORKER")
    args_addr = Param.Addr("LAUNCH_ARGS: address of the argument record")
    args_bytes = Param.UInt64("LAUNCH_ARGS_BYTES")
    events_file = Param.String(
        "worker-events.csv path, under the output directory"
    )
    timing_version = Param.UInt64(
        "EPIC_TIMING_VERSION of the compiler repository's runtime/include/epic_timing.h"
    )


class EpicPageMapping(ScopedEnum):
    vals = ["rotate", "channel", "local"]


class EpicFlashChannel(DmaDevice):
    """One flash channel: its dies, the channel bus, the transfer sequence."""

    type = "EpicFlashChannel"
    cxx_class = "gem5::EpicFlashChannel"
    cxx_header = "dev/epic/flash_channel.hh"

    pio_addr = Param.Addr("register block address")
    pio_size = Param.Addr(0x1000, "register block size")
    pio_latency = Param.Latency("register access latency")
    worker_ctl = Param.EpicWorkerCtl(
        "the worker controller that records events"
    )
    image_file = Param.String(
        "flash contents; byte k is the byte at PPA ppa_base + k"
    )
    ppa_base = Param.Addr("PPA of the image's first byte")
    dies = Param.Unsigned("dies on the channel")
    page_bytes = Param.Unsigned("flash page size")
    read_latency = Param.Latency("sense time of one page")
    bus_rate = Param.MemoryBandwidth("channel bus data rate")
    command_overhead = Param.Latency("fixed bus time of one transfer")
    local_rate = Param.MemoryBandwidth(
        "nfp_local's rate, which a transfer's bytes pass"
    )
    mapping = Param.EpicPageMapping(
        "Global page placement or channel-local pages for probes"
    )
    channels = Param.Unsigned("number of flash channels")


class EpicSlmDma(DmaDevice):
    """The NFP's DMA engine and the part of SLM the launch names."""

    type = "EpicSlmDma"
    cxx_class = "gem5::EpicSlmDma"
    cxx_header = "dev/epic/slm_dma.hh"

    pio_addr = Param.Addr("register block address")
    pio_size = Param.Addr(0x1000, "register block size")
    pio_latency = Param.Latency("register access latency")
    worker_ctl = Param.EpicWorkerCtl(
        "the worker controller that records events"
    )
    regions = VectorParam.AddrRange("SLM address ranges the device holds")
    images = VectorParam.String("initial contents, one file per region")
    final_file = Param.String("file the regions are written to at completion")
    dma_overhead = Param.Latency("fixed time of one DMA before its data moves")
    slm_rate = Param.MemoryBandwidth("the SLM port's rate")
    local_rate = Param.MemoryBandwidth("nfp_local's rate")
    descriptors = Param.Unsigned(
        "DMAs the engine holds, the one it serves included"
    )
