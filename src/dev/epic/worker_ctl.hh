#ifndef EPIC_DEV_WORKER_CTL_HH
#define EPIC_DEV_WORKER_CTL_HH

#include <string>
#include <vector>

#include "dev/io_device.hh"
#include "params/EpicWorkerCtl.hh"

namespace gem5
{

class EpicSlmDma;
class EpicFlashChannel;

/** One row of worker-events.csv. */
struct EpicWorkerEvent
{
    std::string kind;
    Tick begin = 0;
    Tick end = 0;
    Addr slmAddr = 0;
    Addr localAddr = 0;
    Addr ppa = 0;
    uint64_t bytes = 0;
    uint64_t polls = 0;
    uint64_t token = 0;
    uint64_t waitOffset = 0;
    Tick compute = 0;
};

class EpicWorkerCtl : public BasicPioDevice
{
  public:
    /** Which completion counter a status read polls. */
    enum class Poll
    {
        None,
        Flash,
        Dma
    };

    PARAMS(EpicWorkerCtl);
    EpicWorkerCtl(const Params &p);

    Tick read(PacketPtr pkt) override;
    Tick write(PacketPtr pkt) override;

    EpicWorkerEvent issue(EpicWorkerEvent event, Tick ready = 0);
    void await(Poll kind, uint64_t issued, uint64_t token);
    void poll(Poll kind, uint64_t completed);
    void retire(Poll kind, uint64_t token, const EpicWorkerEvent &event);
    void record(const EpicWorkerEvent &event);
    /** The SLM whose contents are written out when the worker completes. */
    void attachSlm(EpicSlmDma *device);
    void attachFlash(EpicFlashChannel *device);
    void checkLocal(Addr address, uint64_t bytes) const;

  private:
    void finish(uint64_t status);
    void writeEvents();

    std::vector<EpicWorkerEvent> events;
    Tick computeStart = 0;
    Poll pollKind = Poll::None;
    EpicWorkerEvent pollRun;
    uint64_t assertCondition = 0;
    uint64_t assertValue = 0;
    bool finished = false;
    std::string consoleLine;
    EpicSlmDma *slm = nullptr;
    EpicFlashChannel *flash = nullptr;
};

} // namespace gem5

#endif
