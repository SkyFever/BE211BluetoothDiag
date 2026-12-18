// SPDX-License-Identifier: GPL-2.0-or-later
//
// BE211BluetoothDiag: firmware-boot-only diagnostic for the Intel BE211
// (Scorpius Peak, ScP) PCIe Bluetooth function 8086:E476 on Panther Lake.
//
// What it does, once per boot, about 10 seconds after matching:
//   ROM version -> IML upload/boot -> DSBR -> OP upload/boot -> DDC
//   -> Read BD_ADDR / Read Local Version -> clean reset and release.
// Every step is published as an ioreg property and logged with IOLog.
//
// What it never does: no Apple Bluetooth classes, no bluetoothd injection,
// no PLDR/_PRR (that would also reset the Wi-Fi side), nothing to the Wi-Fi
// function 8086:E440.
//
// DIAG-5 (be211bt_stage=4): after stage 3 passes, the controller is left
// running ("live") and an administrator-only user client lets the be211ctl
// tool send raw HCI frames and read what comes back (HCI Reset, version
// queries, inquiry, LE scan). The controller is reset and released again when
// be211ctl exits, after be211bt_live seconds with no client (default 600), or
// before system sleep, restart or power off.
//
// The PCIe transport (rom/layout/irq/hci/firmware-plan headers) is taken
// unchanged from jkbuha/BE201Bluetooth (GPL-2.0-or-later), pinned in the
// workflow. Only ScP-specific checks and the standalone flow live here.

#include <IOKit/IOService.h>
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/pci/IOPCIDevice.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <kern/thread_call.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODMACommand.h>
#include <IOKit/IOMapper.h>
#include <kern/task.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOMessage.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include "layout.hpp"
#include "irq.hpp"
#include "rom.hpp"
#include "startup-idle.hpp"
#include "firmware-plan.hpp"
#include "firmware.hpp"
#include "hci.hpp"

// IOLog output did not show up in dmesg or log show on the test machine, so
// every line also goes into the "DiagLog" ioreg property (last 64 lines).
// Each line starts with the uptime in seconds, to line up with airportd's
// @[uptime] stamps in "log show".
#define DLOG(fmt, ...) do { char _line[192]; uint64_t _ms = uptimeMs(); \
    snprintf(_line, sizeof(_line), "BE211BTDiag: [%llu.%03llu] " fmt, _ms / 1000, _ms % 1000, ##__VA_ARGS__); \
    IOLog("%s\n", _line); appendLog(_line); } while (0)

static uint64_t uptimeMs() {
    uint64_t abs = 0, ns = 0;
    clock_get_uptime(&abs);
    absolutetime_to_nanoseconds(abs, &ns);
    return ns / 1000000ULL;
}

namespace {
constexpr uint32_t kPCIID = 0xe4768086U;        // 8086:E476 Scorpius PTL-H404
constexpr uint16_t kTopCNVi = 0x00a0;            // ScP (CNVi 0xA00, step 0)
constexpr uint16_t kTopCNVr = 0x01a1;            // WhP2 (CNVr 0xA10, step 1)
constexpr unsigned kHWPlatform = 0x37, kHWVariantScP = 0x1f;
constexpr unsigned kImgBootloader = 1, kImgIML = 2, kImgOP = 3;
// Value read on this machine with:
//   nvram E65D8884-D4AF-4B20-8D03-772ECC3DA531:UefiCnvCommonDSBR
//   -> %00%b1%00%00%00  (u8 header 0x00, le32 dsbr 0x000000b1)
constexpr uint32_t kDefaultDSBR = 0xb1;
const char *kDSBRKey = "E65D8884-D4AF-4B20-8D03-772ECC3DA531:UefiCnvCommonDSBR";

// Find a TLV in a 0xfc05 Command Complete (event header 6 bytes).
bool tlv(const uint8_t *e, unsigned size, unsigned type, uint32_t &out) {
    if (size < 6) return false;
    for (unsigned o = 6; o + 2 <= size;) {
        unsigned t = e[o], n = e[o + 1]; o += 2;
        if (n > size - o) return false;
        if (t == type) {
            out = 0;
            for (unsigned i = 0; i < n && i < 4; i++) out |= uint32_t(e[o + i]) << (8 * i);
            return true;
        }
        o += n;
    }
    return false;
}
unsigned variant(const BTFirmware::Version &v) { return (v.bt >> 16) & 63; }
unsigned platform(const BTFirmware::Version &v) { return (v.bt >> 8) & 255; }
}

struct BTMMIO {
    IOMemoryMap *map;
    uint32_t read(unsigned off) { return *reinterpret_cast<volatile uint32_t *>(map->getVirtualAddress() + off); }
    void write(unsigned off, uint32_t value) { *reinterpret_cast<volatile uint32_t *>(map->getVirtualAddress() + off) = value; OSSynchronizeIO(); }
    void byte(unsigned off, uint8_t value) { *reinterpret_cast<volatile uint8_t *>(map->getVirtualAddress() + off) = value; OSSynchronizeIO(); }
    void sleep(unsigned ms) { IOSleep(ms); }
    void barrier() { OSSynchronizeIO(); }
};

// Received packets waiting for be211ctl (live mode only). Each slot holds
// one H4 frame: packet type byte, then the HCI packet.
struct BTRxRing {
    static constexpr unsigned Slots = 256, SlotSize = 1040;
    uint8_t data[Slots][SlotSize]; uint16_t length[Slots];
    unsigned head = 0, count = 0, dropped = 0, oversize = 0;
    void push(unsigned type, const volatile uint8_t *p, unsigned n) {
        if (n + 1 > SlotSize) { ++oversize; return; }
        if (count == Slots) { ++dropped; return; }
        unsigned i = (head + count) % Slots;
        data[i][0] = uint8_t(type);
        for (unsigned j = 0; j < n; j++) data[i][1 + j] = p[j];
        length[i] = uint16_t(n + 1); ++count;
    }
    unsigned pop(uint8_t *out, unsigned capacity) {
        if (!count) return 0;
        unsigned n = length[head];
        if (n > capacity) return 0;
        memcpy(out, data[head], n);
        head = (head + 1) % Slots; --count; return n;
    }
};

struct BTDiagDevice {
    BTMMIO mmio; BTPCIIRQ *irq; unsigned packets = 0; BTRxRing *ring = nullptr;
    uint32_t read(unsigned o) { return mmio.read(o); }
    void write(unsigned o, uint32_t v) { mmio.write(o, v); }
    void sleep(unsigned n) { mmio.sleep(n); }
    void barrier() { OSSynchronizeIO(); }
    BTGP0 armBoot(unsigned b, uint8_t *m, uint64_t r) { return irq->armBoot(b, m, r); }
    void cancelBoot() { irq->cancelBoot(); }
    BTGP0 gp0Snapshot() { return irq->snapshot(); }
    void packet(unsigned type, const volatile uint8_t *p, unsigned n) { ++packets; if (ring) ring->push(type, p, n); }
};

// One physically contiguous, 128-byte aligned DMA block.
// BE201Bluetooth's allocator relied on VT-d to make IOVM space contiguous.
// With no IOMMU (DeviceDMAHasMapper = No, as on this machine) a plain
// IOBufferMemoryDescriptor of 128 KB+ splits into several physical segments,
// so the buffers must be allocated physically contiguous, like itlwm does.
struct BTDiagDMA {
    IOBufferMemoryDescriptor *mem = nullptr; IODMACommand *cmd = nullptr;
    uint64_t address = 0; IOReturn result = kIOReturnSuccess; unsigned segments = 0;
    const char *phase = "unallocated";
    bool allocate(unsigned size, IOMapper *mapper) {
        mem = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
                  kIODirectionInOut | kIOMemoryPhysicallyContiguous, size, 0xFFFFFFFFFFFFF000ULL);
        if (!mem) { phase = "contiguous-buffer-allocation-failed"; return false; }
        bzero(mem->getBytesNoCopy(), size);
        cmd = IODMACommand::withSpecification(IODMACommand::OutputHost64, 64, size, IODMACommand::kMapped, 0, 128, mapper);
        if (!cmd) { phase = "dma-command-allocation-failed"; return false; }
        result = cmd->setMemoryDescriptor(mem);
        if (result != kIOReturnSuccess) { phase = "dma-prepare-failed"; return false; }
        UInt64 offset = 0; UInt32 count = 1; IODMACommand::Segment64 seg = {};
        result = cmd->gen64IOVMSegments(&offset, &seg, &count);
        segments = count;
        if (result != kIOReturnSuccess) { phase = "segment-generation-failed"; return false; }
        if (count != 1 || offset != size || seg.fLength != size || !seg.fIOVMAddr || (seg.fIOVMAddr & 127)) {
            phase = "not-one-aligned-complete-segment"; return false;
        }
        address = seg.fIOVMAddr; phase = "prepared"; return true;
    }
    IOReturn release() {
        IOReturn r = kIOReturnSuccess;
        if (cmd) { r = cmd->clearMemoryDescriptor(); cmd->release(); cmd = nullptr; }
        if (mem) { mem->release(); mem = nullptr; }
        address = 0; return r;
    }
    ~BTDiagDMA() { release(); }
};
// block: 0 = metadata/context (4 KB), 1 = TX 32x4 KB, 2 = RX 64x4 KB, 3 = debug fragment table.
// dbg: the 4 MB firmware debug area as 16 separate 256 KB chunks, each listed
// in the fragment table, so no 4 MB contiguous allocation is needed.
struct BTBuffers { BTDiagDMA block[4]; BTDiagDMA dbg[16]; };

class BE211BluetoothDiag : public IOService {
    OSDeclareDefaultStructors(BE211BluetoothDiag)
    IOPCIDevice *device = nullptr;
    thread_call_t worker = nullptr, liveTimer = nullptr;
    IOLock *lock = nullptr;
    IONotifier *powerNotifier = nullptr;
    bool stopping = false, ran = false;
    unsigned pmOffset = 0, liveSeconds = 600;
    OSArray *diagLog = nullptr;
    // Controller state. Kept in the object so live mode can outlive diagnose().
    BTBuffers *buffers = nullptr; IOMemoryMap *mapping = nullptr; BTPCIIRQ *irq = nullptr;
    BTDiagDevice *io = nullptr; BTHCI<BTDiagDevice> *hci = nullptr; BTRxRing *ring = nullptr;
    bool touched = false, started = false, deviceOpen = false;
    enum LiveState : unsigned { LivePending = 0, LiveOn = 1, LiveStopped = 2, LiveNotStarted = 3 };
    unsigned liveState = LivePending;
    void appendLog(const char *line) {
        if (!diagLog) return;
        if (diagLog->getCount() >= 64) diagLog->removeObject(0);
        if (auto str = OSString::withCString(line)) { diagLog->setObject(str); str->release(); }
        // Publish a fresh copy: the array in the registry is never changed after
        // it is set, so a concurrent ioreg read can't see it mid-update.
        if (auto copy = OSArray::withArray(diagLog)) { setProperty("DiagLog", copy); copy->release(); }
    }
    void run();
    void diagnose();
    void phase(const char *key, const char *value) { setProperty(key, value); DLOG("%s = %s", key, value); }
    void num(const char *key, uint64_t v, unsigned bits = 32) { setProperty(key, (unsigned long long)v, bits); }
    void cleanup();
    void report(const char *result);
    void shutdownController();
    void enterLive();
    void leaveLive(const char *why);   // lock held
    void liveTimerFired();
    static IOReturn powerMessage(void *target, void *, UInt32 type, IOService *, void *, vm_size_t);
public:
    bool start(IOService *provider) override;
    void stop(IOService *provider) override;
    void free() override;
    using IOService::newUserClient;
    IOReturn newUserClient(task_t task, void *security, UInt32 type, IOUserClient **handler) override;
    // be211ctl interface; each takes the lock.
    void liveStatus(uint64_t *out);
    IOReturn liveSend(const uint8_t *frame, unsigned length);
    IOReturn liveReceive(uint8_t *out, unsigned capacity, unsigned &length);
    IOReturn liveStop(const char *why);
};
OSDefineMetaClassAndStructors(BE211BluetoothDiag, IOService)

bool BE211BluetoothDiag::start(IOService *provider) {
    auto dev = OSDynamicCast(IOPCIDevice, provider);
    if (!dev || dev->configRead32(0) != kPCIID) return false;
    if (!IOService::start(provider)) return false;
    setProperty("DiagVersion", "BE211-BT-DIAG-5 (staged 0-3, stage 4 = live HCI for be211ctl, no bluetoothd, uptime stamps)");
    diagLog = OSArray::withCapacity(64);
    num("StartUptimeMs", uptimeMs(), 64);
    setProperty("FirmwareSet", "intel/ibt-00a0-01a1 (iml, pci.sfi, pci.ddc)");

    uint8_t bytes[256] = {};
    for (unsigned off = 0; off < sizeof(bytes); off += 4) {
        uint32_t v = dev->configRead32(off);
        for (unsigned i = 0; i < 4; i++) bytes[off + i] = uint8_t(v >> (8 * i));
    }
    setProperty("PCIConfiguration", bytes, sizeof(bytes));
    num("PCICommandAtStart", dev->configRead16(kIOPCIConfigCommand));
    bool visited[256] = {};
    uint8_t ptr = bytes[0x34];
    for (unsigned n = 0; (bytes[6] & 0x10) && ptr && n < 48; n++) {
        if (ptr < 0x40 || ptr > 0xfc || (ptr & 3) || visited[ptr]) { setProperty("CapabilityStatus", "malformed-or-cyclic"); break; }
        visited[ptr] = true;
        switch (bytes[ptr]) {
            case 1: pmOffset = ptr; num("PMCapabilityOffset", ptr);
                if (ptr <= 0xf8) num("PCIPowerStateAtStart", bytes[ptr + 4] & 3); break;
            case 5: num("MSICapabilityOffset", ptr); break;
            case 0x10: num("PCIeCapabilityOffset", ptr); break;
            case 0x11: num("MSIXCapabilityOffset", ptr);
                num("MSIXTableEntries", ((bytes[ptr + 2] | (bytes[ptr + 3] << 8)) & 0x7ff) + 1); break;
        }
        ptr = bytes[ptr + 1];
    }

    device = dev; device->retain();
    lock = IOLockAlloc();
    unsigned off = 0, delay = 10;
    PE_parse_boot_argn("be211bt_off", &off, sizeof(off));
    PE_parse_boot_argn("be211bt_delay", &delay, sizeof(delay));
    if (delay > 120) delay = 120;
    PE_parse_boot_argn("be211bt_live", &liveSeconds, sizeof(liveSeconds));
    if (liveSeconds < 30) liveSeconds = 30;
    if (liveSeconds > 3600) liveSeconds = 3600;
    if (lock && !off) {
        worker = thread_call_allocate_with_options([](thread_call_param_t a, thread_call_param_t) {
            static_cast<BE211BluetoothDiag *>(a)->run();
        }, this, THREAD_CALL_PRIORITY_KERNEL, THREAD_CALL_OPTIONS_ONCE);
        liveTimer = thread_call_allocate_with_options([](thread_call_param_t a, thread_call_param_t) {
            static_cast<BE211BluetoothDiag *>(a)->liveTimerFired();
        }, this, THREAD_CALL_PRIORITY_KERNEL, THREAD_CALL_OPTIONS_ONCE);
        // Live mode must never run across sleep, restart or power off.
        powerNotifier = registerPrioritySleepWakeInterest(&BE211BluetoothDiag::powerMessage, this);
    }
    if (off) phase("DiagPhase", "disabled-by-be211bt_off");
    else if (!worker) phase("DiagPhase", "worker-setup-failed");
    else {
        uint64_t deadline = 0;
        clock_interval_to_deadline(delay, kSecondScale, &deadline);
        thread_call_enter_delayed(worker, deadline);
        num("DiagDelaySeconds", delay);
        phase("DiagPhase", "scheduled");
    }
    registerService();
    return true;
}

void BE211BluetoothDiag::run() {
    if (!lock) return;
    IOLockLock(lock);
    if (!stopping && !ran) { ran = true; diagnose(); }
    IOLockUnlock(lock);
}

void BE211BluetoothDiag::cleanup() {
    if (lock) { IOLockLock(lock); stopping = true; leaveLive("driver-stopping"); IOLockUnlock(lock); }
    if (powerNotifier) { powerNotifier->remove(); powerNotifier = nullptr; }
    if (worker) { thread_call_cancel_wait(worker); thread_call_free(worker); worker = nullptr; }
    if (liveTimer) { thread_call_cancel_wait(liveTimer); thread_call_free(liveTimer); liveTimer = nullptr; }
    if (device) { device->release(); device = nullptr; }
}
void BE211BluetoothDiag::stop(IOService *provider) { cleanup(); IOService::stop(provider); }
void BE211BluetoothDiag::free() {
    cleanup();
    if (lock) { IOLockFree(lock); lock = nullptr; }
    if (diagLog) { diagLog->release(); diagLog = nullptr; }
    IOService::free();
}

void BE211BluetoothDiag::diagnose() {
    phase("DiagPhase", "starting");
    if (device->isOpen() || !device->open(this)) { liveState = LiveNotStarted; phase("DiagPhase", "pci-function-owned-by-another-driver"); return; }
    deviceOpen = true;

    // DSBR: boot-arg override > live NVRAM variable > value measured on this laptop.
    uint32_t dsbr = kDefaultDSBR; const char *dsbrSource = "built-in-default-0xb1";
    if (auto options = IORegistryEntry::fromPath("/options", gIODTPlane)) {
        if (auto obj = options->copyProperty(kDSBRKey)) {
            if (auto data = OSDynamicCast(OSData, obj)) {
                if (data->getLength() == 5) {   // Linux: struct { u8 header; le32 dsbr; } __packed
                    auto b = static_cast<const uint8_t *>(data->getBytesNoCopy());
                    dsbr = uint32_t(b[1]) | (uint32_t(b[2]) << 8) | (uint32_t(b[3]) << 16) | (uint32_t(b[4]) << 24);
                    dsbrSource = "nvram";
                    setProperty("DSBRNVRAMRaw", data);
                } else dsbrSource = "nvram-wrong-size-using-default";
            }
            obj->release();
        }
        options->release();
    }
    uint32_t dsbrArg = 0;
    if (PE_parse_boot_argn("be211bt_dsbr", &dsbrArg, sizeof(dsbrArg))) { dsbr = dsbrArg; dsbrSource = "boot-arg"; }
    uint8_t dsbrCmd[2] = { uint8_t(dsbr & 1), uint8_t((dsbr >> 4) & 0xf) };
    num("DSBRValue", dsbr); setProperty("DSBRSource", dsbrSource);
    setProperty("DSBRCommand", dsbrCmd, sizeof(dsbrCmd));
    unsigned force = 0; PE_parse_boot_argn("be211bt_force", &force, sizeof(force));
    // be211bt_dbgwifi=1: current Linux default for this chip. Firmware traces go
    // to the Wi-Fi debug block, and no host debug buffer is given (mode 6, addr 0).
    // be211bt_stage: how far to go. 0 = read registers only: no reset, no ROM
    // start, nothing written to the controller (for checking Wi-Fi side effects).
    // 1 (default) = ROM alive + ROM version only, no firmware upload.
    // 2 = also IML upload/boot/version + DSBR. 3 = everything.
    // 4 = everything, then stay live for be211ctl (DIAG-5).
    // Note: the FUNC_CTRL reset that stage 1+ does is what Linux calls the
    // "shared hardware reset"; Linux does it while iwlwifi runs, but itlwm's
    // ScP support is new, so stage 0 vs 1 tells whether it disturbs Wi-Fi.
    unsigned stage = 1; PE_parse_boot_argn("be211bt_stage", &stage, sizeof(stage));
    if (stage > 4) stage = 4;
    num("StageLimit", stage);
    unsigned dbgWifi = 0; PE_parse_boot_argn("be211bt_dbgwifi", &dbgWifi, sizeof(dbgWifi));
    setProperty("DebugOutputMode", dbgWifi ? "wifi-dbgc (mode 6, no host buffer)" : "host-dram (mode 1, 16x256 KB)");

    // Wake the function to D0 if firmware left it in D3hot.
    if (pmOffset) {
        uint16_t pmcsr = device->configRead16(pmOffset + 4);
        num("PCIPowerStateBefore", pmcsr & 3);
        if (pmcsr & 3) { device->configWrite16(pmOffset + 4, pmcsr & ~3U); IOSleep(20); }
        num("PCIPowerStateAfter", device->configRead16(pmOffset + 4) & 3);
        if (device->configRead16(pmOffset + 4) & 3) { liveState = LiveNotStarted; phase("DiagPhase", "could-not-enter-D0"); device->close(this); deviceOpen = false; return; }
    }

    buffers = new BTBuffers;
    auto mapper = IOMapper::copyMapperForDevice(device);
    setProperty("DeviceDMAHasMapper", mapper != nullptr);
    const unsigned sizes[] = { 4096, 131072, 262144, 4096 };

    auto transaction = [&]() -> const char * {
        if (!buffers) return "allocation-failed";
        auto dmaFail = [&](unsigned index, BTDiagDMA &d) -> const char * {
            num("DMAFailureBuffer", index); setProperty("DMAFailurePhase", d.phase);
            num("DMAIOReturn", uint32_t(d.result)); num("DMASegmentCount", d.segments);
            return "dma-allocation-failed (see DMAFailurePhase)";
        };
        for (unsigned i = 0; i < 4; i++) if (!buffers->block[i].allocate(sizes[i], mapper)) return dmaFail(i, buffers->block[i]);
        for (unsigned i = 0; i < 16; i++) if (!buffers->dbg[i].allocate(262144, mapper)) return dmaFail(10 + i, buffers->dbg[i]);
        auto &b = buffers->block;
        auto meta = static_cast<uint8_t *>(b[0].mem->getBytesNoCopy());
        auto frag = static_cast<uint8_t *>(b[3].mem->getBytesNoCopy());
        BTLayout::build(meta, b[0].address, b[1].address, b[2].address, frag, b[3].address, buffers->dbg[0].address);
        for (unsigned i = 0; i < 16; i++) BTLayout::put(frag, 16 + 12 * i, buffers->dbg[i].address, 8);
        if (dbgWifi) {   // ctx_info: dbgc_addr @112, dbgc_size @120, dbg_output_mode bits 4..7 of dword @124
            BTLayout::put(meta + BTLayout::CTX, 112, 0, 8);
            BTLayout::put(meta + BTLayout::CTX, 120, 0, 4);
            BTLayout::put(meta + BTLayout::CTX, 124, 0x60, 4);
        }
        for (unsigned i = 0; i < 4; i++) if (b[i].cmd->synchronize(kIODirectionOut) != kIOReturnSuccess) return "initial-dma-sync-failed";
        for (unsigned i = 0; i < 16; i++) if (buffers->dbg[i].cmd->synchronize(kIODirectionOut) != kIOReturnSuccess) return "initial-dma-sync-failed";
        num("DMAMetadataAddress", b[0].address, 64); num("DMATXAddress", b[1].address, 64);
        num("DMARXAddress", b[2].address, 64); num("DMADebugFragmentAddress", b[3].address, 64);

        device->setBusMasterEnable(false);
        device->setMemoryEnable(true);
        if ((device->configRead16(kIOPCIConfigCommand) & 2) == 0) return "memory-enable-failed";
        mapping = device->mapDeviceMemoryWithRegister(kIOPCIConfigBaseAddress0, kIOMapInhibitCache);
        if (!mapping || !mapping->getVirtualAddress() || mapping->getLength() < 0x3000) return "bar-mapping-failed";
        num("BAR0Length", mapping->getLength(), 64);
        BTMMIO mmio{mapping};
        const unsigned regs[] = { 0x028, 0x09c, 0x024, 0x108, 0x10c, 0x110, 0x114, 0x118, 0x11c, 0x12c, 0x180 };
        const char *names[] = { "MMIO_HW_REV", "MMIO_RF_ID", "MMIO_FUNC_CTRL", "MMIO_BOOT_STAGE", "MMIO_IPC_CONTROL", "MMIO_IPC_STATUS",
                                "MMIO_SLEEP_CONTROL", "MMIO_CI_ADDR_LO", "MMIO_CI_ADDR_HI", "MMIO_IMG_RESPONSE", "MMIO_MBOX_STATUS" };
        for (unsigned i = 0; i < 11; i++) num(names[i], mmio.read(regs[i]));
        if (mmio.read(0x024) == 0xffffffffU) return "registers-read-ffffffff";
        if (stage == 0) return "PASS-stage-0-read-only (no reset, no ROM start, nothing written)";

        // First point where the controller may be written (idle recovery can reset it).
        num("FirstWriteUptimeMs", uptimeMs(), 64);
        auto idle = BE201Native::prepareIdle(mmio, touched);
        if (idle == BE201Native::IdleResult::UnknownState) {
            if (!force) return "controller-not-idle-at-start (boot-arg be211bt_force=1 resets it anyway)";
            touched = true;
            if (!BTROM::reset(mmio)) return "forced-reset-failed";
            mmio.write(0x118, 0); mmio.write(0x11c, 0);
            setProperty("ForcedResetFromUnknownState", true);
        } else if (idle == BE201Native::IdleResult::ResetFailed) return "idle-recovery-reset-failed";
        setProperty("IdleRecovered", idle == BE201Native::IdleResult::Recovered);

        // Linux order: config_pcie -> reset -> IRQ setup -> enable_bt.
        touched = true;
        phase("DiagPhase", "initial-reset");
        device->setBusMasterEnable(true);
        if ((device->configRead16(kIOPCIConfigCommand) & 6) != 6) return "pci-enable-failed";
        num("InitialResetUptimeMs", uptimeMs(), 64);
        if (!BTROM::reset(mmio)) return "initial-reset-failed";
        irq = new BTPCIIRQ;
        if (!irq) return "irq-allocation-failed";
        if (!irq->setup(device)) {
            setProperty("IRQSetupFailure", irq->failurePhase());
            uint64_t details[16]{}; irq->diagnostics(details);
            setProperty("IRQSetupDetails", details, sizeof details);
            return "irq-route-setup-failed";
        }
        mmio.write(0x2804, 0xffffffffU); mmio.write(0x280c, 0xffffffffU);
        mmio.write(0x2800, 0xffffffffU); mmio.write(0x2808, 0xffffffffU);
        const unsigned causes[] = { 0, 1, 32, 35, 37 };
        for (unsigned c : causes) mmio.byte(0x2880 + c, 0x80);
        mmio.write(0x280c, ~(1U | 8U | 32U));   // Linux unmasks GP0, HW exception and FW trigger
        if (!irq->arm()) return "irq-arm-failed";

        phase("DiagPhase", "starting-ROM");
        started = true;
        const BTGP0 gp0Before = irq->snapshot();
        bool romReady = BTROM::start(mmio, b[0].address + BTLayout::CTX);
        num("ROMBootStage", mmio.read(0x108));
        num("ROMImageResponse", mmio.read(0x12c));
        num("ROMFunctionControl", mmio.read(0x24));
        DLOG("ROM start: ready=%d stage=0x%08x func=0x%08x", romReady, mmio.read(0x108), mmio.read(0x24));
        if (!romReady) return "rom-start-failed-or-timeout";

        // On ScP the ROM bit (0) is already set before the ROM is alive (bit 23):
        // DIAG-2 read 0x00010001, and the alive GP0 came later with 0x20db0001.
        // Doorbells rung before that are lost. Linux enable_bt() waits for the
        // GP0 alive interrupt before start_rx() and the first command; do the same.
        phase("DiagPhase", "waiting-for-ROM-alive");
        unsigned aliveWait = 0; const char *aliveSource = nullptr; uint32_t aliveStage = 0;
        for (; aliveWait < 3000; aliveWait += 5) {
            BTGP0 now = irq->snapshot();
            if (now.generation > gp0Before.generation) { aliveSource = "GP0-interrupt"; aliveStage = now.stage; break; }
            IOSleep(5);
        }
        if (!aliveSource) {
            uint32_t s = mmio.read(0x108);
            if (s != 0xffffffffU && (s & (1U << 23))) { aliveSource = "ALIVE-bit-polled-no-interrupt"; aliveStage = s; }
        }
        num("ROMAliveWaitMS", aliveWait); num("ROMAliveStage", aliveStage);
        setProperty("ROMAliveSource", aliveSource ? aliveSource : "timeout");
        DLOG("ROM alive: %s after %u ms, stage=0x%08x", aliveSource ? aliveSource : "timeout", aliveWait, aliveStage);
        if (!aliveSource) return "ROM-alive-timeout (no GP0 interrupt, ALIVE bit not set)";
        if (aliveStage == 0xffffffffU || (aliveStage & 0x6c00)) return "ROM-alive-reports-error-or-lockdown";
        if (!(aliveStage & 1)) return "ROM-alive-without-ROM-stage";

        io = new BTDiagDevice{{mapping}, irq};
        if (!io) return "state-allocation-failed";
        hci = new BTHCI<BTDiagDevice>(*io, meta, static_cast<uint8_t *>(b[1].mem->getBytesNoCopy()),
                                      static_cast<uint8_t *>(b[2].mem->getBytesNoCopy()), b[1].address, b[2].address);
        if (!hci) return "state-allocation-failed";
        auto &h = *hci;
        h.queues(); mmio.write(0x2804, ~3U);

        auto version = [&](const char *name, BTFirmware::Version &v) -> bool {
            const uint8_t param = 0xff;
            if (!h.command(0xfc05, &param, 1)) return false;
            setProperty(name, h.reply, h.replyLength);
            return BTFirmware::version(h.reply, h.replyLength, v);
        };
        auto verify = [&](const char *name) -> bool {
            bool ok = h.verification();
            if (h.secureSeen) setProperty(name, h.secureEvent, sizeof(h.secureEvent));
            return ok;
        };

        BTFirmware::Version rv;
        if (!version("ROMVersionEvent", rv)) return "ROM-version-command-or-parse-failed";
        char fwname[48];
        snprintf(fwname, sizeof(fwname), "ibt-%04x-%04x", BTFirmware::top(rv.cnvi), BTFirmware::top(rv.cnvr));
        setProperty("DeviceWantsFirmware", fwname);
        num("ROMCNViTop", rv.cnvi); num("ROMCNVrTop", rv.cnvr); num("ROMCNViBT", rv.bt);
        num("ROMImageType", rv.image); num("ROMSBEType", rv.sbe);
        uint32_t apiLock = 0, unlockPolicy = 0;
        if (tlv(h.reply, h.replyLength, 0x2b, apiLock)) num("ROMAPILock", apiLock);
        if (tlv(h.reply, h.replyLength, 0x3c, unlockPolicy)) num("ROMUnlockPolicy", unlockPolicy);
        DLOG("ROM: wants %s variant 0x%x platform 0x%x image %u sbe %u", fwname, variant(rv), platform(rv), rv.image, rv.sbe);
        if (platform(rv) != kHWPlatform || variant(rv) != kHWVariantScP) return "ROM-not-ScP-variant";
        if (BTFirmware::top(rv.cnvi) != kTopCNVi || BTFirmware::top(rv.cnvr) != kTopCNVr) return "ROM-wants-different-firmware (see DeviceWantsFirmware)";
        if (rv.image == kImgOP) return "already-in-operational-firmware";
        if (rv.image != kImgBootloader) return "ROM-unexpected-image-type";
        if (rv.sbe != 1) return "ROM-not-ECDSA-secure-boot";
        if (stage < 2) return "PASS-stage-1-ROM-version (be211bt_stage=2 loads IML)";

        BTFirmware::Plan imlPlan, opPlan;
        if (!BTFirmware::plan(btIML, sizeof(btIML), imlPlan) || !BTFirmware::plan(btOP, sizeof(btOP), opPlan)) return "SFI-structural-validation-failed";
        num("IMLBootAddress", imlPlan.boot); num("OPBootAddress", opPlan.boot);

        phase("FirmwarePhase", "uploading-IML");
        h.secureSeen = h.secureOK = h.secureFailed = false;
        if (!BTFirmware::upload(h, btIML, sizeof(btIML))) return "IML-upload-failed";
        if (!verify("IMLSecureResultEvent")) return "IML-secure-verification-failed";
        phase("FirmwarePhase", "booting-IML");
        if (!h.boot(imlPlan.boot, 2)) return "IML-boot-failed";
        BTFirmware::Version iv;
        if (!version("IMLVersionEvent", iv)) return "IML-version-command-or-parse-failed";
        num("IMLImageType", iv.image); setProperty("IMLFirmwareID", iv.id);
        if (tlv(h.reply, h.replyLength, 0x2b, apiLock)) num("IMLAPILock", apiLock);
        if (tlv(h.reply, h.replyLength, 0x3c, unlockPolicy)) num("IMLUnlockPolicy", unlockPolicy);
        if (variant(iv) != kHWVariantScP || iv.image != kImgIML) return "IML-version-mismatch";
        if (strcmp(iv.id, "pci")) return "IML-reports-unexpected-firmware-ID (see IMLFirmwareID)";
        setProperty("IMLBooted", true);
        // Linux sends DSBR in the IML stage for ScP. unlocker.sfi (api_lock &&
        // unlock_policy==1) is not in linux-firmware; Linux skips it too.
        phase("FirmwarePhase", "DSBR");
        if (!h.command(0xfc0a, dsbrCmd, 2)) return "IML-DSBR-command-failed";
        if (stage < 3) return "PASS-stage-2-IML-booted-and-DSBR (be211bt_stage=3 loads operational firmware)";

        phase("FirmwarePhase", "uploading-operational-image");
        h.secureSeen = h.secureOK = h.secureFailed = false;
        if (!BTFirmware::upload(h, btOP, sizeof(btOP))) return "OP-upload-failed";
        if (!verify("OPSecureResultEvent")) return "OP-secure-verification-failed";
        phase("FirmwarePhase", "booting-operational-image");
        if (!h.boot(opPlan.boot, 4)) return "OP-boot-or-D0-handshake-failed";
        BTFirmware::Version ov;
        if (!version("OPVersionEvent", ov)) return "OP-version-command-or-parse-failed";
        num("OPImageType", ov.image); setProperty("OPFirmwareID", ov.id);
        if (ov.image != kImgOP || variant(ov) != kHWVariantScP) return "OP-version-mismatch";
        setProperty("OperationalFirmwareBooted", true);

        // DDC: length-prefixed records, each sent as its own 0xfc8b
        // (Linux btintel_load_ddc_config). This file has 2 records (4 + 11 bytes).
        unsigned records = 0;
        for (unsigned o = 0; o < sizeof(btDDC);) {
            unsigned n = unsigned(btDDC[o]) + 1;
            if (n > sizeof(btDDC) - o) return "invalid-DDC-file";
            if (!h.command(0xfc8b, btDDC + o, n)) { num("DDCRecordsApplied", records); return "DDC-command-failed"; }
            o += n; ++records;
        }
        num("DDCRecordsApplied", records);

        if (!h.command(0x1009, nullptr, 0)) return "Read-BD-ADDR-failed";
        setProperty("ReadBDAddressEvent", h.reply, h.replyLength);
        if (h.replyLength >= 12) {
            char addr[24]; const uint8_t *a = h.reply + 6;
            snprintf(addr, sizeof(addr), "%02x:%02x:%02x:%02x:%02x:%02x", a[5], a[4], a[3], a[2], a[1], a[0]);
            setProperty("BDAddress", addr); DLOG("BD_ADDR %s", addr);
        }
        if (!h.command(0x1001, nullptr, 0)) return "Read-Local-Version-failed";
        setProperty("ReadLocalVersionEvent", h.reply, h.replyLength);
        return "PASS-operational-firmware-and-HCI-queries";
    };

    const char *result = transaction();
    if (mapper) mapper->release();
    report(result);
    if (stage >= 4 && !strcmp(result, "PASS-operational-firmware-and-HCI-queries")) { enterLive(); return; }
    liveState = LiveNotStarted;
    shutdownController();
}

// Publishes the queue snapshot and counters. Lock held.
void BE211BluetoothDiag::report(const char *result) {
    // Queue state: index arrays the device writes (cr_*) and the host
    // writes (tr_*), host cursors, and the cause/status registers.
    if (hci && mapping && mapping->getVirtualAddress() && mapping->getLength() >= 0x3000) {
        BTMMIO mmio{mapping};
        auto m = reinterpret_cast<volatile uint8_t *>(buffers->block[0].mem->getBytesNoCopy());
        auto u16 = [&](unsigned o) -> uint32_t { return uint32_t(m[o]) | (uint32_t(m[o + 1]) << 8); };
        uint32_t q[16] = {
            u16(BTLayout::TRH), u16(BTLayout::TRH + 2), u16(BTLayout::TRT), u16(BTLayout::TRT + 2),
            u16(BTLayout::CRH), u16(BTLayout::CRH + 2), u16(BTLayout::CRT), u16(BTLayout::CRT + 2),
            hci->txHead, hci->rxPost, hci->rxTail,
            mmio.read(0x2800), mmio.read(0x2808), mmio.read(0x180), mmio.read(0x110), mmio.read(0x12c) };
        setProperty("HCIQueueSnapshot", q, sizeof(q));
        DLOG("queues: trh %u/%u trt %u/%u crh %u/%u crt %u/%u sw tx %u post %u tail %u",
             q[0], q[1], q[2], q[3], q[4], q[5], q[6], q[7], q[8], q[9], q[10]);
        DLOG("regs: fh 0x%08x hw 0x%08x mbox 0x%08x ipc 0x%08x img 0x%08x stage 0x%08x",
             q[11], q[12], q[13], q[14], q[15], mmio.read(0x108));
    }
    if (result) phase("FirmwarePhase", result);
    if (hci) {
        num("HCICommandCount", hci->commands); num("HCIEventCount", hci->events);
        num("HCILastOpcode", hci->lastOpcode); num("HCILastStatus", hci->lastStatus);
        num("HCITotalWaitMS", hci->slept);
        if (hci->error) { setProperty("HCIError", hci->error); DLOG("HCI error %s after opcode 0x%04x", hci->error, hci->lastOpcode); }
        if (hci->lastVendorLength) setProperty("LastVendorEvent", hci->lastVendor, hci->lastVendorLength);
    }
    if (io) num("RXPackets", io->packets);
    if (ring) { num("LiveRXDropped", ring->dropped); num("LiveRXOversize", ring->oversize); }
}

// Resets the controller and releases everything. Lock held.
void BE211BluetoothDiag::shutdownController() {
    if (!deviceOpen) return;
    bool quiescent = false;
    if (mapping && mapping->getVirtualAddress() && mapping->getLength() >= 0x3000) {
        BTMMIO mmio{mapping};
        num("FinalBootStage", mmio.read(0x108));
        num("FinalImageResponse", mmio.read(0x12c));
        num("FinalFunctionControl", mmio.read(0x24));
        if (irq) {
            BTGP0 history[8]; unsigned n = irq->copyHistory(history);
            setProperty("GP0History", history, n * sizeof(BTGP0));
            num("GP0Count", irq->snapshot().generation);
            num("IRQEvents", irq->eventCount()); num("IRQCauses", irq->causes());
            irq->mask();
        }
        if (touched) {
            mmio.write(0x2804, 0xffffffffU); mmio.write(0x280c, 0xffffffffU);
            num("ShutdownResetUptimeMs", uptimeMs(), 64);
            quiescent = BTROM::reset(mmio);
            device->setBusMasterEnable(false); IOSleep(20);
            quiescent = quiescent && !(device->configRead16(kIOPCIConfigCommand) & 4);
            if (quiescent) {
                mmio.write(0x118, 0); mmio.write(0x11c, 0);
                quiescent = mmio.read(0x118) == 0 && mmio.read(0x11c) == 0 && mmio.read(0x108) == 0;
            }
        } else quiescent = true;
    } else quiescent = !touched;
    if (irq) { irq->close(); irq->release(); irq = nullptr; }
    device->setBusMasterEnable(false);
    if (hci) { delete hci; hci = nullptr; }
    if (io) { delete io; io = nullptr; }
    if (ring) { IOFree(ring, sizeof(BTRxRing)); ring = nullptr; }
    if (mapping) { mapping->release(); mapping = nullptr; }
    // If the reset cannot be proven, keep DMA memory alive until reboot.
    if (quiescent && buffers) delete buffers;
    buffers = nullptr;
    setProperty("DMABuffersRetained", !quiescent);
    setProperty("ShutdownVerified", quiescent);
    setProperty("ROMStartAttempted", started);
    device->setMemoryEnable(false);
    num("PCICommandAfter", device->configRead16(kIOPCIConfigCommand));
    device->close(this); deviceOpen = false;
    phase("DiagPhase", quiescent ? "done" : "done-shutdown-not-verified");
}

// Lock held. The controller is up in operational firmware; keep it running.
void BE211BluetoothDiag::enterLive() {
    ring = static_cast<BTRxRing *>(IOMalloc(sizeof(BTRxRing)));
    if (!ring || !io || !hci) { liveState = LiveNotStarted; phase("DiagPhase", "live-setup-failed"); shutdownController(); return; }
    bzero(ring, sizeof(BTRxRing));
    io->ring = ring;
    liveState = LiveOn;
    setProperty("LiveMode", true);
    num("LiveIdleLimitSeconds", liveSeconds);
    phase("DiagPhase", "live (sudo ./be211ctl test)");
    if (liveTimer) {
        uint64_t deadline = 0;
        clock_interval_to_deadline(liveSeconds, kSecondScale, &deadline);
        thread_call_enter_delayed(liveTimer, deadline);
    }
}

// Lock held.
void BE211BluetoothDiag::leaveLive(const char *why) {
    if (liveState != LiveOn) return;
    liveState = LiveStopped;
    if (io) io->ring = nullptr;
    setProperty("LiveMode", false);
    setProperty("LiveStopReason", why);
    DLOG("live mode ends: %s", why);
    report(nullptr);
    shutdownController();
}

void BE211BluetoothDiag::liveTimerFired() {
    if (!lock) return;
    IOLockLock(lock);
    if (liveState == LiveOn) {
        if (!isOpen()) leaveLive("no-client-within-be211bt_live-seconds");
        else if (liveTimer && !stopping) {
            uint64_t deadline = 0;
            clock_interval_to_deadline(liveSeconds, kSecondScale, &deadline);
            thread_call_enter_delayed(liveTimer, deadline);
        }
    }
    IOLockUnlock(lock);
}

IOReturn BE211BluetoothDiag::powerMessage(void *target, void *, UInt32 type, IOService *, void *, vm_size_t) {
    auto self = static_cast<BE211BluetoothDiag *>(target);
    if (self && self->lock && (type == kIOMessageSystemWillSleep || type == kIOMessageSystemWillPowerOff ||
                               type == kIOMessageSystemWillRestart)) {
        IOLockLock(self->lock);
        self->leaveLive(type == kIOMessageSystemWillSleep ? "system-sleep" : "system-restart-or-power-off");
        IOLockUnlock(self->lock);
    }
    return kIOReturnSuccess;
}

void BE211BluetoothDiag::liveStatus(uint64_t *out) {
    IOLockLock(lock);
    out[0] = 1;                       // API version
    out[1] = liveState;
    out[2] = ring ? ring->count : 0;
    out[3] = ring ? ring->dropped + ring->oversize : 0;
    out[4] = hci ? hci->commands : 0;
    out[5] = hci ? hci->events : 0;
    out[6] = (hci && hci->error) ? 1 : 0;
    IOLockUnlock(lock);
}

IOReturn BE211BluetoothDiag::liveSend(const uint8_t *frame, unsigned length) {
    if (!BTWire::outgoing(frame, length)) return kIOReturnBadArgument;
    IOLockLock(lock);
    IOReturn r = kIOReturnSuccess;
    if (liveState != LiveOn || !hci) r = kIOReturnNotReady;
    else if (!hci->consume()) r = kIOReturnIOError;
    else if (!hci->txDone || hci->standardResetPending) r = kIOReturnBusy;
    else if (!hci->raw(frame, length)) r = hci->error ? kIOReturnIOError : kIOReturnBusy;
    if (r == kIOReturnIOError && hci && hci->error) { setProperty("HCIError", hci->error); DLOG("live HCI error %s", hci->error); }
    IOLockUnlock(lock);
    return r;
}

IOReturn BE211BluetoothDiag::liveReceive(uint8_t *out, unsigned capacity, unsigned &length) {
    length = 0;
    IOLockLock(lock);
    IOReturn r = kIOReturnSuccess;
    if (liveState == LiveOn && hci && !hci->consume()) {
        r = kIOReturnIOError;
        if (hci->error) { setProperty("HCIError", hci->error); DLOG("live HCI error %s", hci->error); }
    }
    if (ring) length = ring->pop(out, capacity);
    else if (liveState != LiveOn) r = kIOReturnNotReady;
    IOLockUnlock(lock);
    return length ? kIOReturnSuccess : r;
}

IOReturn BE211BluetoothDiag::liveStop(const char *why) {
    IOLockLock(lock);
    leaveLive(why);
    IOLockUnlock(lock);
    return kIOReturnSuccess;
}

// be211ctl's connection: administrator only, one client at a time.
//   0 status  -> 7 scalars (API 1, state, queued, dropped, commands, events, error)
//   1 send    <- one H4 frame (command, ACL, SCO or ISO), kIOReturnBusy if the
//                previous frame is not done yet
//   2 receive -> one H4 frame, or 0 bytes if nothing is waiting
//   3 stop    -> reset the controller and leave live mode
class BE211BluetoothDiagClient : public IOUserClient {
    OSDeclareDefaultStructors(BE211BluetoothDiagClient)
    BE211BluetoothDiag *owner = nullptr;
    bool used = false;   // sent or received a frame: closing then ends live mode
public:
    bool start(IOService *provider) override {
        auto p = OSDynamicCast(BE211BluetoothDiag, provider);
        if (!p || !IOUserClient::start(provider) || !p->open(this)) return false;
        owner = p; owner->retain();
        setProperty("IOUserClientDefaultLocking", true);
        return true;
    }
    IOReturn clientClose() override {
        if (owner) { if (used) owner->liveStop("be211ctl-closed"); if (owner->isOpen(this)) owner->close(this); }
        terminate();
        return kIOReturnSuccess;
    }
    void free() override {
        if (owner) { if (owner->isOpen(this)) owner->close(this); owner->release(); owner = nullptr; }
        IOUserClient::free();
    }
    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *a, IOExternalMethodDispatch *, OSObject *, void *) override {
        if (!owner || !a) return kIOReturnNotReady;
        if (a->structureInputDescriptor || a->structureOutputDescriptor || a->asyncWakePort) return kIOReturnBadArgument;
        switch (selector) {
        case 0:
            if (a->scalarInputCount || a->structureInputSize || a->scalarOutputCount < 7 || !a->scalarOutput) return kIOReturnBadArgument;
            a->scalarOutputCount = 7; owner->liveStatus(a->scalarOutput); return kIOReturnSuccess;
        case 1:
            if (a->scalarInputCount || a->scalarOutputCount || !a->structureInput || a->structureInputSize < 2 ||
                a->structureInputSize > BTWire::MaxFrame) return kIOReturnBadArgument;
            used = true;
            return owner->liveSend(static_cast<const uint8_t *>(a->structureInput), a->structureInputSize);
        case 2: {
            if (a->scalarInputCount || a->scalarOutputCount || a->structureInputSize || !a->structureOutput ||
                a->structureOutputSize < BTRxRing::SlotSize) return kIOReturnBadArgument;
            unsigned n = 0; used = true;
            IOReturn r = owner->liveReceive(static_cast<uint8_t *>(a->structureOutput), a->structureOutputSize, n);
            a->structureOutputSize = n; return r;
        }
        case 3:
            if (a->scalarInputCount || a->scalarOutputCount || a->structureInputSize) return kIOReturnBadArgument;
            return owner->liveStop("be211ctl-stop");
        }
        return kIOReturnUnsupported;
    }
};
OSDefineMetaClassAndStructors(BE211BluetoothDiagClient, IOUserClient)

IOReturn BE211BluetoothDiag::newUserClient(task_t task, void *security, UInt32 type, IOUserClient **handler) {
    if (!handler || type) return kIOReturnBadArgument;
    *handler = nullptr;
    if (IOUserClient::clientHasPrivilege(task, kIOClientPrivilegeAdministrator) != kIOReturnSuccess) return kIOReturnNotPrivileged;
    auto client = new BE211BluetoothDiagClient;
    if (!client) return kIOReturnNoMemory;
    if (!client->initWithTask(task, security, type) || !client->attach(this) || !client->start(this)) {
        if (client->getProvider()) client->detach(this);
        client->release();
        return kIOReturnBusy;
    }
    *handler = client;
    return kIOReturnSuccess;
}
