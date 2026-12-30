#include "dev/epic/worker_ctl.hh"

#include <algorithm>
#include <iostream>
#include <limits>

#include "base/logging.hh"
#include "base/output.hh"
#include "dev/epic/epic_timing.hh"
#include "dev/epic/flash_channel.hh"
#include "dev/epic/slm_dma.hh"
#include "mem/packet_access.hh"
#include "epic_nfp_regs.h"
#include "sim/cur_tick.hh"
#include "sim/sim_exit.hh"

namespace gem5
{

namespace
{

std::string
nanoseconds(Tick tick)
{
    const Tick per_ns = sim_clock::as_int::ns;
    return csprintf("%u.%03u", tick / per_ns, tick % per_ns * 1000 / per_ns);
}

const char *
pollKindName(EpicWorkerCtl::Poll poll)
{ return poll == EpicWorkerCtl::Poll::Flash ? "wait_read" : "wait_dma"; }

} // anonymous namespace

EpicWorkerCtl::EpicWorkerCtl(const Params &p)
    : BasicPioDevice(p, EPIC_REGS_BLOCK)
{
    fatal_if(p.pio_addr != EPIC_WORKER_CTL_BASE,
             "EpicWorkerCtl at %#x; epic_nfp_regs.h places it at %#x",
             p.pio_addr, EPIC_WORKER_CTL_BASE);
    fatal_if(p.timing_version != EPIC_TIMING_VERSION,
             "EpicWorkerCtl: the compiler's runtime/include/epic_timing.h is version "
             "%llu; this gem5 was built with version %d: rebuild it with "
             "EPIC_REPO naming that repository",
             p.timing_version, EPIC_TIMING_VERSION);
}

EpicWorkerEvent
EpicWorkerCtl::issue(EpicWorkerEvent event, Tick ready)
{
    event.compute = event.begin - std::max(computeStart, ready);
    computeStart = event.begin;
    return event;
}

void
EpicWorkerCtl::await(Poll kind, uint64_t issued, uint64_t token)
{
    fatal_if(!token || token > issued || pollKind != Poll::None,
             "EpicWorkerCtl: invalid wait for token %llu", token);
    pollKind = kind;
    pollRun = {pollKindName(kind)};
    pollRun.token = token;
    pollRun.waitOffset = issued - token;
}

void
EpicWorkerCtl::poll(Poll kind, uint64_t completed)
{
    if (kind != pollKind)
        return;
    if (!pollRun.polls) {
        pollRun.begin = curTick();
        pollRun = issue(pollRun);
    }
    ++pollRun.polls;
    if (completed >= pollRun.token) {
        pollRun.end = curTick();
        record(pollRun);
        pollKind = Poll::None;
    }
}

void
EpicWorkerCtl::retire(Poll kind, uint64_t token, const EpicWorkerEvent &event)
{
    // Replay charges the stall up to retirement. The last poll still costs CPU time.
    if (kind == pollKind && pollRun.polls && token == pollRun.token)
        computeStart = curTick();
    record(event);
}

void
EpicWorkerCtl::record(const EpicWorkerEvent &event)
{ events.push_back(event); }

Tick
EpicWorkerCtl::read(PacketPtr pkt)
{
    panic_if(pkt->getSize() != 8, "EpicWorkerCtl: %u-byte read at %#x",
             pkt->getSize(), pkt->getAddr());
    const Addr offset = pkt->getAddr() - pioAddr;
    uint64_t value = 0;
    switch (offset) {
        case EPIC_WORKER_LAUNCH_KERNEL:
            value = params().kernel_index;
            break;
        case EPIC_WORKER_LAUNCH_WORKER:
            value = params().worker;
            break;
        case EPIC_WORKER_LAUNCH_ARGS:
            value = params().args_addr;
            break;
        case EPIC_WORKER_LAUNCH_ARGS_BYTES:
            value = params().args_bytes;
            break;
        default:
            panic("EpicWorkerCtl: read of write-only or unmapped offset %#x",
                  offset);
    }
    pkt->setLE<uint64_t>(value);
    pkt->makeResponse();
    return pioDelay;
}

Tick
EpicWorkerCtl::write(PacketPtr pkt)
{
    panic_if(pkt->getSize() != 8, "EpicWorkerCtl: %u-byte write at %#x",
             pkt->getSize(), pkt->getAddr());
    const Addr offset = pkt->getAddr() - pioAddr;
    const uint64_t value = pkt->getLE<uint64_t>();
    switch (offset) {
        case EPIC_WORKER_STATUS:
            if (value == EPIC_STATUS_RUNNING) {
                record({"launch", 0, curTick()});
            } else if (value == EPIC_STATUS_DONE ||
                       value == EPIC_STATUS_ASSERT_FAILED) {
                finish(value);
            } else {
                panic("EpicWorkerCtl: STATUS written with %u", value);
            }
            break;
        case EPIC_WORKER_ASSERT_CONDITION:
            assertCondition = value;
            break;
        case EPIC_WORKER_ASSERT_VALUE:
            assertValue = value;
            break;
        case EPIC_WORKER_CONSOLE:
            if (value == '\n') {
                std::cout << "nfp: " << consoleLine << std::endl;
                consoleLine.clear();
            } else {
                consoleLine.push_back((char)value);
            }
            break;
        default:
            panic("EpicWorkerCtl: write of read-only or unmapped offset %#x",
                  offset);
    }
    pkt->makeResponse();
    return pioDelay;
}

void
EpicWorkerCtl::finish(uint64_t status)
{
    panic_if(finished, "EpicWorkerCtl: STATUS written after completion");
    if (status == EPIC_STATUS_DONE) {
        const size_t dmas = slm ? slm->pending() : 0;
        const size_t reads = flash ? flash->pending() : 0;
        fatal_if(dmas || reads,
                 "EpicWorkerCtl: DONE with %u DMA and %u flash transfers "
                 "pending; wait for each token", dmas, reads);
    }
    finished = true;
    record(issue({"done", curTick(), curTick()}));
    writeEvents();
    if (slm) {
        slm->writeImage();
    }
    if (status == EPIC_STATUS_DONE) {
        exitSimulationLoopClassic("epic worker done", 0);
    } else {
        exitSimulationLoopClassic(
            csprintf("epic worker assertion failed: condition %d value %d",
                     assertCondition, (int64_t)assertValue),
            3);
    }
}

void
EpicWorkerCtl::writeEvents()
{
    std::stable_sort(events.begin(), events.end(),
                     [](const EpicWorkerEvent &a, const EpicWorkerEvent &b) {
                         return a.begin < b.begin;
                     });
    OutputStream *file = simout.create(params().events_file);
    std::ostream &os = *file->stream();
    os << "seq,kind,t_begin_ns,t_end_ns,slm_addr,local_addr,ppa,bytes,polls,"
          "token,wait_offset,compute_ns\n";
    for (size_t i = 0; i < events.size(); i++) {
        const EpicWorkerEvent &e = events[i];
        os << i << ',' << e.kind << ',' << nanoseconds(e.begin) << ','
           << nanoseconds(e.end) << ',' << csprintf("%#x", e.slmAddr) << ','
           << csprintf("%#x", e.localAddr) << ',' << csprintf("%#x", e.ppa)
           << ',' << e.bytes << ',' << e.polls << ',' << e.token << ','
           << e.waitOffset << ',' << nanoseconds(e.compute) << '\n';
    }
    simout.close(file);
}

void
EpicWorkerCtl::attachSlm(EpicSlmDma *device)
{
    fatal_if(slm, "EpicWorkerCtl: a second SLM DMA device");
    slm = device;
}

void
EpicWorkerCtl::attachFlash(EpicFlashChannel *device)
{
    fatal_if(flash, "EpicWorkerCtl: a second flash channel");
    flash = device;
}

void
EpicWorkerCtl::checkLocal(Addr address, uint64_t bytes) const
{
    const auto &range = params().local_range;
    // DmaDevice takes an int length. Check both ends before allocation.
    fatal_if(!bytes || bytes > std::numeric_limits<int>::max() ||
                 address < range.start() || address >= range.end() ||
                 bytes > range.end() - address,
             "EpicWorkerCtl: invalid local transfer at %#x of %llu bytes",
             address, bytes);
}

} // namespace gem5
