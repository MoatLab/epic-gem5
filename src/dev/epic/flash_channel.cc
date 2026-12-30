#include "dev/epic/flash_channel.hh"

#include <algorithm>

#include "base/logging.hh"
#include "mem/packet_access.hh"
#include "epic_hash.h"
#include "epic_nfp_regs.h"
#include "sim/cur_tick.hh"

namespace gem5
{

EpicFlashChannel::Transfer::Transfer(EpicFlashChannel *owner)
    : start(
          [this, owner] {
              owner->dmaWrite(event.localAddr, event.bytes, &written,
                              data.data());
          },
          "epic flash transfer start"),
      written(
          [this, owner] {
              owner->schedule(finish, std::max(curTick(), readEnd));
          },
          "epic flash transfer written"),
      finish(
          [this, owner] {
              finished = true;
              event.end = curTick();
              owner->retire();
          },
          "epic flash transfer finish")
{}

EpicFlashChannel::EpicFlashChannel(const Params &p)
    : DmaDevice(p),
      workerCtl(*p.worker_ctl),
      pioAddr(p.pio_addr),
      pioDelay(p.pio_latency),
      readLatency(p.read_latency),
      bus(epicResource(EPIC_RESOURCE_BUS, p.command_overhead, p.bus_rate)),
      local(epicResource(EPIC_RESOURCE_LOCAL_MEMORY, 0, p.local_rate)),
      pageBytes(p.page_bytes),
      image(p.image_file, std::ios::binary | std::ios::ate),
      imageBytes(image.tellg()),
      dies(p.dies)
{
    fatal_if(p.pio_addr != EPIC_FLASH_BASE,
             "EpicFlashChannel at %#x; epic_nfp_regs.h places it at %#x",
             p.pio_addr, EPIC_FLASH_BASE);
    fatal_if(!image, "EpicFlashChannel: cannot open image %s", p.image_file);
    fatal_if(p.dies == 0 || p.page_bytes == 0,
             "EpicFlashChannel: %u dies of %u-byte pages", p.dies,
             p.page_bytes);
    fatal_if(imageBytes % pageBytes != 0,
             "EpicFlashChannel: image %s holds %llu bytes, not whole %u-byte "
             "pages",
             p.image_file, imageBytes, pageBytes);
    fatal_if(workerCtl.params().worker >= p.channels,
             "EpicFlashChannel: worker %llu outside %u channels",
             workerCtl.params().worker, p.channels);
    workerCtl.attachFlash(this);
}

AddrRangeList
EpicFlashChannel::getAddrRanges() const
{ return {RangeSize(pioAddr, params().pio_size)}; }

uint64_t
EpicFlashChannel::pageOf(Addr address) const
{
    fatal_if(address < params().ppa_base ||
                 (address - params().ppa_base) % pageBytes != 0,
             "EpicFlashChannel: PPA %#x is not a page start of the image at "
             "%#x",
             address, params().ppa_base);
    const uint64_t page = (address - params().ppa_base) / pageBytes;
    fatal_if(page >= imageBytes / pageBytes,
             "EpicFlashChannel: PPA %#x is page %llu; the image holds %llu",
             address, page, imageBytes / pageBytes);
    return page;
}

unsigned
EpicFlashChannel::dieOf(uint64_t page) const
{
    const auto &p = params();
    if (p.mapping == EpicPageMapping::local)
        return page % dies.size();
    const auto physical =
        p.mapping == EpicPageMapping::channel ? epic_splitmix64(page) : page;
    fatal_if(epic_flash_channel(physical, p.channels) != workerCtl.params().worker,
             "EpicFlashChannel: page %llu is on another channel", page);
    return epic_flash_die(physical, p.channels, dies.size());
}

void
EpicFlashChannel::sense(Addr address)
{
    const Tick now = curTick();
    const uint64_t page = pageOf(address);
    EpicFlashDie &die = dies[dieOf(page)];
    EpicWorkerEvent event{"sense", now, now};
    event.ppa = address;
    const Tick freeAt = die.free_at;
    epic_flash_die_sense(&die, page, readLatency, now);
    if (die.free_at != freeAt) {
        event.end = die.sensing.ready;
        event.bytes = pageBytes;
    }
    workerCtl.record(event);
}

void
EpicFlashChannel::transfer()
{
    const Tick now = curTick();
    fatal_if(pageOffset >= pageBytes || bytes > pageBytes - pageOffset,
             "EpicFlashChannel: transfer of %llu bytes at offset %llu of a "
             "%u-byte page",
             bytes, pageOffset, pageBytes);
    workerCtl.checkLocal(localAddr, bytes);
    const uint64_t page = pageOf(ppa);
    const Tick ready = std::max(
        now, epic_flash_die_take(&dies[dieOf(page)], page, readLatency, now));
    const Tick busStart =
        epic_serve(&busFreeAt, ready, (Tick)epic_page_bus_time(&bus, bytes));

    retired.clear();
    auto t = std::make_unique<Transfer>(this);
    t->event = workerCtl.issue({"read", now});
    t->event.ppa = ppa;
    t->event.localAddr = localAddr;
    t->event.bytes = bytes;
    t->readEnd = epic_read_end(busStart, bytes, &bus, &local);
    t->data.resize(bytes);
    image.seekg(page * pageBytes + pageOffset);
    image.read((char *)t->data.data(), bytes);
    fatal_if(!image, "EpicFlashChannel: reading page %llu of %s failed", page,
             params().image_file);
    schedule(t->start, busStart);
    inFlight.push_back(std::move(t));
    issued++;
}

void
EpicFlashChannel::retire()
{
    while (!inFlight.empty() && inFlight.front()->finished) {
        workerCtl.retire(EpicWorkerCtl::Poll::Flash, ++done,
                         inFlight.front()->event);
        // The transfer's own event may be the caller; free it later.
        retired.push_back(std::move(inFlight.front()));
        inFlight.pop_front();
    }
}

Tick
EpicFlashChannel::read(PacketPtr pkt)
{
    panic_if(pkt->getSize() != 8, "EpicFlashChannel: %u-byte read at %#x",
             pkt->getSize(), pkt->getAddr());
    const Addr offset = pkt->getAddr() - pioAddr;
    uint64_t value;
    switch (offset) {
        case EPIC_FLASH_ISSUED:
            value = issued;
            break;
        case EPIC_FLASH_DONE:
            workerCtl.poll(EpicWorkerCtl::Poll::Flash, done);
            value = done;
            break;
        case EPIC_FLASH_DIE: {
            value = dieOf(pageOf(ppa));
            // epic_ppn_sense reads it after writing the page's PPA;
            // epic_ppn_read after the transfer's CMD.
            if (ppaUnused) {
                EpicWorkerEvent event{"sense_call", curTick(), curTick()};
                event.ppa = ppa;
                workerCtl.record(workerCtl.issue(event));
            }
            break;
        }
        default:
            panic(
                "EpicFlashChannel: read of write-only or unmapped offset %#x",
                offset);
    }
    pkt->setLE<uint64_t>(value);
    pkt->makeResponse();
    return pioDelay;
}

Tick
EpicFlashChannel::write(PacketPtr pkt)
{
    panic_if(pkt->getSize() != 8, "EpicFlashChannel: %u-byte write at %#x",
             pkt->getSize(), pkt->getAddr());
    const Addr offset = pkt->getAddr() - pioAddr;
    const uint64_t value = pkt->getLE<uint64_t>();
    switch (offset) {
        case EPIC_FLASH_PPA:
            ppa = value;
            ppaUnused = true;
            break;
        case EPIC_FLASH_PAGE_OFFSET:
            pageOffset = value;
            break;
        case EPIC_FLASH_BYTES:
            bytes = value;
            break;
        case EPIC_FLASH_LOCAL_ADDR:
            localAddr = value;
            break;
        case EPIC_FLASH_AWAIT:
            workerCtl.await(EpicWorkerCtl::Poll::Flash, issued, value);
            break;
        case EPIC_FLASH_CMD:
            ppaUnused = false;
            if (value == EPIC_FLASH_CMD_SENSE) {
                sense(ppa);
            } else if (value == EPIC_FLASH_CMD_TRANSFER) {
                transfer();
            } else {
                panic("EpicFlashChannel: CMD written with %llu", value);
            }
            break;
        default:
            panic(
                "EpicFlashChannel: write of read-only or unmapped offset %#x",
                offset);
    }
    pkt->makeResponse();
    return pioDelay;
}

} // namespace gem5
