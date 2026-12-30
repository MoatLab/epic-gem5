#include "dev/epic/slm_dma.hh"

#include <algorithm>
#include <fstream>

#include "base/logging.hh"
#include "base/output.hh"
#include "mem/packet_access.hh"
#include "epic_nfp_regs.h"
#include "sim/cur_tick.hh"

namespace gem5
{

EpicSlmDma::Move::Move(EpicSlmDma *owner)
    : start(
          [this, owner] {
              if (inbound) {
                  // Read after any preceding write has committed to SLM.
                  owner->dmaWrite(event.localAddr, event.bytes, &moved, slm);
              } else {
                  owner->dmaRead(event.localAddr, event.bytes, &moved,
                                 data.data());
              }
          },
          "epic slm dma start"),
      moved([this,
             owner] { owner->schedule(finish, std::max(curTick(), dmaEnd)); },
            "epic slm dma moved"),
      finish([owner] { owner->finishFront(); }, "epic slm dma finish")
{}

namespace
{

EpicResource
transferEngine(const EpicSlmDmaParams &p)
{
    EpicResource row{};
    row.kind = EPIC_RESOURCE_TRANSFER_ENGINE;
    row.rows = row.servers = 1;
    row.queue = p.descriptors - 1;
    row.fixed = p.dma_overhead;
    return row;
}

} // anonymous namespace

EpicSlmDma::EpicSlmDma(const Params &p)
    : DmaDevice(p),
      workerCtl(*p.worker_ctl),
      pioAddr(p.pio_addr),
      pioDelay(p.pio_latency),
      engine(transferEngine(p)),
      slmPort(epicResource(EPIC_RESOURCE_SLM_PORT, 0, p.slm_rate)),
      local(epicResource(EPIC_RESOURCE_LOCAL_MEMORY, 0, p.local_rate))
{
    fatal_if(p.pio_addr != EPIC_SLM_DMA_BASE,
             "EpicSlmDma at %#x; epic_nfp_regs.h places it at %#x", p.pio_addr,
             EPIC_SLM_DMA_BASE);
    fatal_if(p.regions.size() != p.images.size(),
             "EpicSlmDma: %u regions but %u images", p.regions.size(),
             p.images.size());
    fatal_if(p.descriptors == 0, "EpicSlmDma: no descriptors");
    for (size_t i = 0; i < p.regions.size(); i++) {
        std::vector<uint8_t> bytes(p.regions[i].size());
        std::ifstream image(p.images[i], std::ios::binary | std::ios::ate);
        fatal_if(!image, "EpicSlmDma: cannot open image %s", p.images[i]);
        fatal_if((uint64_t)image.tellg() != bytes.size(),
                 "EpicSlmDma: image %s holds %llu bytes; region %s needs "
                 "%llu",
                 p.images[i], (uint64_t)image.tellg(),
                 p.regions[i].to_string(), bytes.size());
        image.seekg(0);
        image.read((char *)bytes.data(), bytes.size());
        fatal_if(!image, "EpicSlmDma: cannot read image %s", p.images[i]);
        storage.push_back(std::move(bytes));
    }
    workerCtl.attachSlm(this);
}

AddrRangeList
EpicSlmDma::getAddrRanges() const
{ return {RangeSize(pioAddr, params().pio_size)}; }

uint8_t *
EpicSlmDma::slmBytes(Addr address, uint64_t bytes)
{
    for (size_t i = 0; i < storage.size(); i++) {
        const AddrRange &region = params().regions[i];
        if (address >= region.start() && address < region.end() &&
            bytes <= region.end() - address) {
            return storage[i].data() + (address - region.start());
        }
    }
    fatal("EpicSlmDma: %llu SLM bytes at %#x outside launch regions",
          bytes, address);
}

void
EpicSlmDma::issue(uint64_t direction)
{
    fatal_if(direction != EPIC_DMA_SLM_TO_LOCAL &&
                 direction != EPIC_DMA_LOCAL_TO_SLM,
             "EpicSlmDma: CTRL written with %llu", direction);
    fatal_if(inFlight.size() >= (size_t)epic_engine_descriptors(&engine),
             "EpicSlmDma: CTRL written with no free descriptor");
    workerCtl.checkLocal(localAddr, bytes);
    auto move = std::make_unique<Move>(this);
    move->slm = slmBytes(slmAddr, bytes);
    move->inbound = direction == EPIC_DMA_SLM_TO_LOCAL;
    move->event = workerCtl.issue(
        {move->inbound ? "dma_in" : "dma_out", curTick()}, descriptorReady);
    move->event.slmAddr = slmAddr;
    move->event.localAddr = localAddr;
    move->event.bytes = bytes;
    if (!move->inbound)
        move->data.resize(bytes);
    inFlight.push_back(std::move(move));
    issued++;
    if (inFlight.size() == 1)
        startFront();
}

void
EpicSlmDma::startFront()
{
    Move &move = *inFlight.front();
    const Tick begin = epic_dma_begin(move.event.begin, curTick(), &engine);
    const uint64_t size = move.event.bytes;
    const Tick slm_end = begin + (Tick)(size / slmPort.rate);
    move.dmaEnd = epic_dma_end(begin, size, slm_end, &local);
    schedule(move.start, begin);
}

void
EpicSlmDma::finishFront()
{
    // The current finish event must survive its own callback.
    if (inFlight.size() == (size_t)epic_engine_descriptors(&engine))
        descriptorReady = curTick();
    retired = std::move(inFlight.front());
    inFlight.pop_front();
    if (!retired->inbound) {
        const auto &data = retired->data;
        std::copy(data.begin(), data.end(), retired->slm);
    }
    retired->event.end = curTick();
    workerCtl.retire(EpicWorkerCtl::Poll::Dma, ++done, retired->event);
    if (!inFlight.empty())
        startFront();
}

void
EpicSlmDma::writeImage() const
{
    OutputStream *file = simout.create(params().final_file, true);
    for (const auto &bytes : storage) {
        file->stream()->write((const char *)bytes.data(), bytes.size());
    }
    simout.close(file);
}

Tick
EpicSlmDma::read(PacketPtr pkt)
{
    panic_if(pkt->getSize() != 8, "EpicSlmDma: %u-byte read at %#x",
             pkt->getSize(), pkt->getAddr());
    const Addr offset = pkt->getAddr() - pioAddr;
    uint64_t value;
    switch (offset) {
        case EPIC_DMA_ISSUED:
            value = issued;
            break;
        case EPIC_DMA_DONE:
            workerCtl.poll(EpicWorkerCtl::Poll::Dma, done);
            value = done;
            break;
        case EPIC_DMA_FREE:
            value = epic_engine_descriptors(&engine) - inFlight.size();
            break;
        default:
            panic("EpicSlmDma: read of write-only or unmapped offset %#x",
                  offset);
    }
    pkt->setLE<uint64_t>(value);
    pkt->makeResponse();
    return pioDelay;
}

Tick
EpicSlmDma::write(PacketPtr pkt)
{
    panic_if(pkt->getSize() != 8, "EpicSlmDma: %u-byte write at %#x",
             pkt->getSize(), pkt->getAddr());
    const Addr offset = pkt->getAddr() - pioAddr;
    const uint64_t value = pkt->getLE<uint64_t>();
    switch (offset) {
        case EPIC_DMA_SLM_ADDR:
            slmAddr = value;
            break;
        case EPIC_DMA_LOCAL_ADDR:
            localAddr = value;
            break;
        case EPIC_DMA_BYTES:
            bytes = value;
            break;
        case EPIC_DMA_CTRL:
            issue(value);
            break;
        case EPIC_DMA_AWAIT:
            workerCtl.await(EpicWorkerCtl::Poll::Dma, issued, value);
            break;
        default:
            panic("EpicSlmDma: write of read-only or unmapped offset %#x",
                  offset);
    }
    pkt->makeResponse();
    return pioDelay;
}

} // namespace gem5
