#ifndef EPIC_DEV_SLM_DMA_HH
#define EPIC_DEV_SLM_DMA_HH

#include <deque>
#include <memory>
#include <vector>

#include "dev/dma_device.hh"
#include "dev/epic/epic_timing.hh"
#include "dev/epic/worker_ctl.hh"
#include "params/EpicSlmDma.hh"
#include "sim/eventq.hh"

namespace gem5
{

/**
 * The core reaches SLM only through this DMA engine. Descriptors
 * transfer data through both memory ports at once, in issue order.
 */
class EpicSlmDma : public DmaDevice
{
  public:
    PARAMS(EpicSlmDma);
    EpicSlmDma(const Params &p);

    AddrRangeList getAddrRanges() const override;
    Tick read(PacketPtr pkt) override;
    Tick write(PacketPtr pkt) override;
    size_t pending() const { return inFlight.size(); }

    /** Writes every region, in parameter order, to final_file. */
    void writeImage() const;

  private:
    struct Move
    {
        EpicWorkerEvent event;
        bool inbound;
        uint8_t *slm;
        std::vector<uint8_t> data;
        Tick dmaEnd = 0; // epic_dma_end
        EventFunctionWrapper start;
        EventFunctionWrapper moved; // the memory access is done
        EventFunctionWrapper finish;
        Move(EpicSlmDma *owner);
    };

    uint8_t *slmBytes(Addr address, uint64_t bytes);
    void issue(uint64_t direction);
    void startFront();
    void finishFront();

    EpicWorkerCtl &workerCtl;
    const Addr pioAddr;
    const Tick pioDelay;
    const EpicResource engine;
    const EpicResource slmPort;
    const EpicResource local;
    std::vector<std::vector<uint8_t>> storage;

    Addr slmAddr = 0;
    Addr localAddr = 0;
    uint64_t bytes = 0;
    uint64_t issued = 0;
    uint64_t done = 0;
    Tick descriptorReady = 0;
    std::deque<std::unique_ptr<Move>> inFlight;
    std::unique_ptr<Move> retired;
};

} // namespace gem5

#endif
