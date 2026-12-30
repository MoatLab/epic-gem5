#ifndef EPIC_DEV_FLASH_CHANNEL_HH
#define EPIC_DEV_FLASH_CHANNEL_HH

#include <deque>
#include <fstream>
#include <memory>
#include <vector>

#include "dev/dma_device.hh"
#include "dev/epic/epic_timing.hh"
#include "dev/epic/worker_ctl.hh"
#include "params/EpicFlashChannel.hh"
#include "sim/eventq.hh"

namespace gem5
{

/**
 * One die can hold a page being sensed and one awaiting transfer.
 * The channel bus serializes transfers to local memory in issue order.
 */
class EpicFlashChannel : public DmaDevice
{
  public:
    PARAMS(EpicFlashChannel);
    EpicFlashChannel(const Params &p);

    AddrRangeList getAddrRanges() const override;
    Tick read(PacketPtr pkt) override;
    Tick write(PacketPtr pkt) override;
    size_t pending() const { return inFlight.size(); }

  private:
    struct Transfer
    {
        EpicWorkerEvent event;
        std::vector<uint8_t> data;
        Tick readEnd = 0; // epic_read_end
        bool finished = false;
        EventFunctionWrapper start;   // the bus takes the page
        EventFunctionWrapper written; // the bytes are in nfp_local
        EventFunctionWrapper finish;
        Transfer(EpicFlashChannel *owner);
    };

    uint64_t pageOf(Addr ppa) const;
    unsigned dieOf(uint64_t page) const;
    void sense(Addr ppa);
    void transfer();
    void retire();

    EpicWorkerCtl &workerCtl;
    const Addr pioAddr;
    const Tick pioDelay;
    const Tick readLatency;
    const EpicResource bus;
    const EpicResource local;
    const unsigned pageBytes;
    std::ifstream image;
    const uint64_t imageBytes;

    std::vector<EpicFlashDie> dies;
    Tick busFreeAt = 0;

    Addr ppa = 0;
    // No CMD since the last PPA write: a DIE read is a sense call's.
    bool ppaUnused = false;
    uint64_t pageOffset = 0;
    uint64_t bytes = 0;
    Addr localAddr = 0;
    uint64_t issued = 0;
    uint64_t done = 0;
    std::deque<std::unique_ptr<Transfer>> inFlight;
    std::vector<std::unique_ptr<Transfer>> retired;
};

} // namespace gem5

#endif
