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
// DIAG-6 (be211bt_stage=5): after stage 3 passes, the controller is left
// running and offered to bluetoothd as the serial port /dev/cu.BLTH, the
// UART path bluetoothd already picks on this machine ("H4BC"). H4 bytes from
// bluetoothd are split into frames and sent to the controller; controller
// packets go back as H4 bytes. Broadcom vendor commands (OGF 0x3f) are never
// sent to the Intel controller, because Intel uses the same opcodes for other
// things (0xfc01 is Intel Reset but Broadcom Write BD_ADDR): the driver
// answers them itself. Every command, vendor command, baud change and open or
// close is written to the "PortLog" ioreg property, without parameters for
// normal commands and without anything that could be a Bluetooth address.
//
// DIAG-6b: vendor command answers now carry the return values bluetoothd's
// own parsers read (first run asserted in _BCM_ReadFWInfoParser on 0xfcfe,
// which had come back with a status byte only). See answerVendor().
//
// DIAG-6c: the Read Local Version answer (0x1001) is logged field by field and,
// with be211bt_lv=1, rewritten before bluetoothd sees it (manufacturer,
// versions, subversion; see the be211bt_lv* fields). The chipset check
// itself runs in Apple's BlueTool helper, which bluetoothd starts for the
// UART "boot" script.
//
// DIAG-7: be211bt_chip defaults to 150 (0x96 = BCM_4364B3, which bluetoothd
// accepts and BlueTool maps to this board), the port poll runs at kernel-high
// thread-call priority, counters are published outside the port lock,
// PortLog leaves out the LE scan loop and 0xfce9 unless be211bt_portlog=1, and
// ACL flow counters (in-controller packets, stream gaps) are published.
//
// Build 8 (plain driver): no boot-args are needed. Defaults are port mode
// (stage 5), Wi-Fi debug output mode (dbgwifi 1), a 5 s start delay, chip 150,
// and a reset when the controller is found in an unknown state (force 1). Every
// diagnostic mode is still there behind its boot-arg. A 100 ms ACL gap is now
// split by where the packet waited: PortACLGapsBluetoothd (nothing was written)
// or PortACLGapsPort (it sat in our port for 20 ms or more).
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
#include <IOKit/serial/IOSerialDriverSync.h>
#include <IOKit/serial/IORS232SerialStreamSync.h>
#include <IOKit/serial/IOSerialKeys.h>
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

// Port mode (stage 5): every received packet also goes to the serial port.
typedef void (*BTPacketSink)(void *context, unsigned type, const volatile uint8_t *p, unsigned n);

struct BTDiagDevice {
    BTMMIO mmio; BTPCIIRQ *irq; unsigned packets = 0; BTRxRing *ring = nullptr;
    BTPacketSink sink = nullptr; void *sinkContext = nullptr;
    uint32_t read(unsigned o) { return mmio.read(o); }
    void write(unsigned o, uint32_t v) { mmio.write(o, v); }
    void sleep(unsigned n) { mmio.sleep(n); }
    void barrier() { OSSynchronizeIO(); }
    BTGP0 armBoot(unsigned b, uint8_t *m, uint64_t r) { return irq->armBoot(b, m, r); }
    void cancelBoot() { irq->cancelBoot(); }
    BTGP0 gp0Snapshot() { return irq->snapshot(); }
    void packet(unsigned type, const volatile uint8_t *p, unsigned n) {
        ++packets;
        if (ring) ring->push(type, p, n);
        if (sink) sink(sinkContext, type, p, n);
    }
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

class BE211BluetoothPort;

class BE211BluetoothDiag : public IOService {
    OSDeclareDefaultStructors(BE211BluetoothDiag)
    friend class BE211BluetoothPort;
    IOPCIDevice *device = nullptr;
    thread_call_t worker = nullptr, liveTimer = nullptr, portTeardown = nullptr;
    IOLock *lock = nullptr;
    IONotifier *powerNotifier = nullptr;
    bool stopping = false, ran = false;
    unsigned pmOffset = 0, liveSeconds = 600;
    OSArray *diagLog = nullptr;
    // Controller state. Kept in the object so live mode can outlive diagnose().
    BTBuffers *buffers = nullptr; IOMemoryMap *mapping = nullptr; BTPCIIRQ *irq = nullptr;
    BTDiagDevice *io = nullptr; BTHCI<BTDiagDevice> *hci = nullptr; BTRxRing *ring = nullptr;
    bool touched = false, started = false, deviceOpen = false;
    enum LiveState : unsigned { LivePending = 0, LiveOn = 1, LiveStopped = 2, LiveNotStarted = 3, LivePort = 4 };
    unsigned liveState = LivePending;
    // Port mode (stage 5).
    BE211BluetoothPort *port = nullptr;
    unsigned vendorReply = 0;          // be211bt_vsc: 0 = answer success, 1 = answer "unknown command"
    unsigned vendorChip = 150;         // be211bt_chip: chip id byte in the 0xfc79 answer (0-255); 150 = 0x96 = BCM_4364B3
    unsigned portVerbose = 0;          // be211bt_portlog=1: log every command, LE scan loop and 0xfce9 included
    // be211bt_lv=1: rewrite the controller's Read Local Version (0x1001) answer
    // on its way to bluetoothd. Each field keeps the controller's value unless
    // its boot-arg is given (0xffffffff = keep). Manufacturer defaults to 0x000f
    // (Broadcom) when the rewrite is on.
    unsigned lvRewrite = 0, lvMfr = 0x000f, lvHciVer = 0xffffffff, lvHciRev = 0xffffffff,
             lvLmpVer = 0xffffffff, lvSubver = 0xffffffff;
    OSArray *portLog = nullptr;
    void appendPortLog(const char *line, bool replaceLast) {
        IOLog("BE211BTPort: %s\n", line);
        if (!portLog) return;
        if (replaceLast && portLog->getCount()) portLog->removeObject(portLog->getCount() - 1);
        if (portLog->getCount() >= 128) portLog->removeObject(0);
        if (auto str = OSString::withCString(line)) { portLog->setObject(str); str->release(); }
        if (auto copy = OSArray::withArray(portLog)) { setProperty("PortLog", copy); copy->release(); }
    }
    void enterPort();
    void portDown(const char *why);    // lock held
    void portTeardownFired();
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
    setProperty("DiagVersion", "BE211-BT-8 (staged 0-3, stage 4 = live HCI for be211ctl, stage 5 = /dev/cu.BLTH for bluetoothd, bcm_vsc.c reply lengths, optional Read Local Version rewrite, chip 150 default, quiet PortLog, ACL flow counters; build 8: port mode by default, 5 s start, forced reset of unknown state, gap source counters)");
    diagLog = OSArray::withCapacity(64);
    portLog = OSArray::withCapacity(128);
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
    unsigned off = 0, delay = 5;
    PE_parse_boot_argn("be211bt_off", &off, sizeof(off));
    PE_parse_boot_argn("be211bt_delay", &delay, sizeof(delay));
    if (delay > 120) delay = 120;
    PE_parse_boot_argn("be211bt_live", &liveSeconds, sizeof(liveSeconds));
    if (liveSeconds < 30) liveSeconds = 30;
    if (liveSeconds > 3600) liveSeconds = 3600;
    PE_parse_boot_argn("be211bt_vsc", &vendorReply, sizeof(vendorReply));
    if (vendorReply > 1) vendorReply = 1;
    PE_parse_boot_argn("be211bt_chip", &vendorChip, sizeof(vendorChip));
    if (vendorChip > 255) vendorChip = 150;
    PE_parse_boot_argn("be211bt_portlog", &portVerbose, sizeof(portVerbose));
    PE_parse_boot_argn("be211bt_lv", &lvRewrite, sizeof(lvRewrite));
    PE_parse_boot_argn("be211bt_mfr", &lvMfr, sizeof(lvMfr));
    PE_parse_boot_argn("be211bt_hciver", &lvHciVer, sizeof(lvHciVer));
    PE_parse_boot_argn("be211bt_hcirev", &lvHciRev, sizeof(lvHciRev));
    PE_parse_boot_argn("be211bt_lmpver", &lvLmpVer, sizeof(lvLmpVer));
    PE_parse_boot_argn("be211bt_subver", &lvSubver, sizeof(lvSubver));
    if (lock && !off) {
        worker = thread_call_allocate_with_options([](thread_call_param_t a, thread_call_param_t) {
            static_cast<BE211BluetoothDiag *>(a)->run();
        }, this, THREAD_CALL_PRIORITY_KERNEL, THREAD_CALL_OPTIONS_ONCE);
        liveTimer = thread_call_allocate_with_options([](thread_call_param_t a, thread_call_param_t) {
            static_cast<BE211BluetoothDiag *>(a)->liveTimerFired();
        }, this, THREAD_CALL_PRIORITY_KERNEL, THREAD_CALL_OPTIONS_ONCE);
        portTeardown = thread_call_allocate_with_options([](thread_call_param_t a, thread_call_param_t) {
            static_cast<BE211BluetoothDiag *>(a)->portTeardownFired();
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
    if (portTeardown) { thread_call_cancel_wait(portTeardown); thread_call_free(portTeardown); portTeardown = nullptr; }
    portTeardownFired();
    if (device) { device->release(); device = nullptr; }
}
void BE211BluetoothDiag::stop(IOService *provider) { cleanup(); IOService::stop(provider); }
void BE211BluetoothDiag::free() {
    cleanup();
    if (lock) { IOLockFree(lock); lock = nullptr; }
    if (diagLog) { diagLog->release(); diagLog = nullptr; }
    if (portLog) { portLog->release(); portLog = nullptr; }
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
    // Port mode is the normal driver: an unknown controller state (for example
    // after a warm restart) is reset, as Linux does. be211bt_force=0 refuses instead.
    unsigned force = 1; PE_parse_boot_argn("be211bt_force", &force, sizeof(force));
    // be211bt_dbgwifi=1: current Linux default for this chip. Firmware traces go
    // to the Wi-Fi debug block, and no host debug buffer is given (mode 6, addr 0).
    // be211bt_stage: how far to go. 0 = read registers only: no reset, no ROM
    // start, nothing written to the controller (for checking Wi-Fi side effects).
    // 1 = ROM alive + ROM version only, no firmware upload.
    // 2 = also IML upload/boot/version + DSBR. 3 = everything.
    // 4 = everything, then stay live for be211ctl (DIAG-5).
    // 5 (default since build 8) = everything, then /dev/cu.BLTH for bluetoothd.
    // Note: the FUNC_CTRL reset that stage 1+ does is what Linux calls the
    // "shared hardware reset"; Linux does it while iwlwifi runs, but itlwm's
    // ScP support is new, so stage 0 vs 1 tells whether it disturbs Wi-Fi.
    unsigned stage = 5; PE_parse_boot_argn("be211bt_stage", &stage, sizeof(stage));
    if (stage > 5) stage = 5;
    num("StageLimit", stage);
    unsigned dbgWifi = 1; PE_parse_boot_argn("be211bt_dbgwifi", &dbgWifi, sizeof(dbgWifi));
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
    if (stage >= 4 && !strcmp(result, "PASS-operational-firmware-and-HCI-queries")) {
        if (stage == 5) enterPort(); else enterLive();
        return;
    }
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
    if (liveState != LiveOn && liveState != LivePort) return;
    if (liveState == LivePort) portDown(why);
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

// ---------------------------------------------------------------------------
// DIAG-6 port mode (be211bt_stage=5): /dev/cu.BLTH for bluetoothd.
//
// bluetoothd 15.8.2 on this machine picks its UART transport ("H4BC") and
// opens /dev/cu.BLTH, retrying for 15 seconds after each start. IOSerialFamily's
// IOSerialBSDClient makes that node from the IORS232SerialStreamSync nub
// below (IOTTYBaseName "BLTH", empty suffix). Everything here runs under the
// driver's one lock; blocked tty calls sleep on that lock.
// ---------------------------------------------------------------------------

template <unsigned N> struct BTByteRing {
    uint8_t data[N]; unsigned head, count;
    unsigned space() const { return N - count; }
    void clear() { head = count = 0; }
    unsigned put(const uint8_t *p, unsigned n) {
        if (n > space()) n = space();
        for (unsigned i = 0; i < n; i++) data[(head + count + i) % N] = p[i];
        count += n; return n;
    }
    void putVolatile(const volatile uint8_t *p, unsigned n) {   // caller checked space()
        for (unsigned i = 0; i < n; i++) data[(head + count + i) % N] = p[i];
        count += n;
    }
    unsigned get(uint8_t *out, unsigned n) {
        if (n > count) n = count;
        for (unsigned i = 0; i < n; i++) out[i] = data[(head + i) % N];
        head = (head + n) % N; count -= n; return n;
    }
};

struct BTPortQueues {
    static constexpr unsigned RXSize = 65536, TXSize = 16384;
    BTByteRing<RXSize> rx;             // H4 bytes for bluetoothd (whole frames only)
    BTByteRing<TXSize> tx;             // bytes from bluetoothd, not yet framed
    uint8_t frame[BTWire::MaxFrame + 8];
    unsigned have, need;               // H4 deframer
    bool ready, logged;                // a whole frame waits to be sent
    // Counters (whole boot).
    uint64_t txBytes, rxBytes;
    unsigned txFrames[6], rxFrames[6]; // by H4 type 1..5
    unsigned vendorAnswered, rxDropped, badBytes, oversizeFrames, busyWaits;
    uint8_t badCapture[32]; unsigned badCaptured;
    struct Entry { uint16_t code; uint16_t vendor; unsigned count; };
    Entry commands[64]; unsigned commandKinds;
    Entry events[48]; unsigned eventKinds;
    uint16_t lastVendorLogged; unsigned vendorRepeat;   // folds bursts such as patch RAM writes
    uint32_t unknownEvents[4]; unsigned unknownEventCount;
    // ACL flow, from what passes the port (no extra commands are sent).
    unsigned aclBuffers;               // controller ACL packet slots (Read Buffer Size)
    int aclInFlight; unsigned aclInFlightMax, aclCreditFull, completedPackets;
    uint64_t lastAclTxMs; unsigned aclGaps40, aclGaps100, aclGapMaxMs;
    uint64_t pendingSinceMs;           // when bluetoothd's oldest unsent bytes were written
    unsigned aclGapsHost, aclGapsPort, aclPortWaitMaxMs;   // 100 ms gaps: who held the data
};

class BE211BluetoothPort : public IOSerialDriverSync {
    OSDeclareDefaultStructors(BE211BluetoothPort)
    friend class BE211BluetoothDiag;
    BE211BluetoothDiag *owner = nullptr;
    IORS232SerialStreamSync *nub = nullptr;
    thread_call_t poll = nullptr;
    BTPortQueues *q = nullptr;
    bool live = false;
    UInt32 state = 0;
    unsigned baud = 115200, dataSize = 8, stopBits = 2, parity = 1, flow = 0, latency = 0;
    unsigned opens = 0, baudChanges = 0, ticks = 0;
    uint64_t openedAt = 0;

    IOLock *lk() const { return owner->lock; }
    void wake() { IOLockWakeup(lk(), &state, false); }
    void log(bool replaceLast, const char *fmt, ...) __attribute__((format(printf, 3, 4)));
    void updateQueueState();
    IOReturn watchLocked(UInt32 *wanted, UInt32 mask);
    void resetDeframer() { q->have = q->need = 0; q->ready = q->logged = false; }
    void count(BTPortQueues::Entry *table, unsigned &kinds, unsigned capacity, uint16_t code, bool vendor);
    void feed();
    bool sendFrame();
    void answerVendor(uint16_t op, const uint8_t *param, unsigned length);
    void drain();
    void fatal(const char *why);
    void armPoll();
    void pollFired();
    void publish();
    void deliver(unsigned type, const volatile uint8_t *p, unsigned n);
public:
    static void sink(void *context, unsigned type, const volatile uint8_t *p, unsigned n) {
        static_cast<BE211BluetoothPort *>(context)->deliver(type, p, n);
    }
    bool setup(BE211BluetoothDiag *driver);
    void deactivate(const char *why);   // lock held
    bool start(IOService *provider) override;
    void stop(IOService *provider) override;
    void free() override;
    IOReturn acquirePort(bool sleep, void *refCon) override;
    IOReturn releasePort(void *refCon) override;
    IOReturn setState(UInt32 newState, UInt32 mask, void *refCon) override;
    UInt32 getState(void *refCon) override;
    IOReturn watchState(UInt32 *wanted, UInt32 mask, void *refCon) override;
    UInt32 nextEvent(void *refCon) override;
    IOReturn executeEvent(UInt32 event, UInt32 data, void *refCon) override;
    IOReturn requestEvent(UInt32 event, UInt32 *data, void *refCon) override;
    IOReturn enqueueEvent(UInt32 event, UInt32 data, bool sleep, void *refCon) override;
    IOReturn dequeueEvent(UInt32 *event, UInt32 *data, bool sleep, void *refCon) override;
    IOReturn enqueueData(UInt8 *buffer, UInt32 size, UInt32 *count, bool sleep, void *refCon) override;
    IOReturn dequeueData(UInt8 *buffer, UInt32 size, UInt32 *count, UInt32 min, void *refCon) override;
};
OSDefineMetaClassAndStructors(BE211BluetoothPort, IOSerialDriverSync)

// Commands bluetoothd repeats all the time once it runs (LE scan cycling, the
// Broadcom scan-filter multiplexer). Left out of PortLog unless be211bt_portlog=1.
static bool noisyOpcode(uint16_t op) {
    return op == 0x200b || op == 0x200c || op == 0x2041 || op == 0x2042 || op == 0xfce9;
}

// Modem lines bluetoothd may look at: always "connected, clear to send".
static constexpr UInt32 kPortLinesIn = PD_RS232_S_CTS | PD_RS232_S_DSR | PD_RS232_S_CAR;
static constexpr UInt32 kPortQueueBits = PD_S_TXQ_MASK | PD_S_RXQ_MASK;

void BE211BluetoothPort::log(bool replaceLast, const char *fmt, ...) {
    char text[160], line[192];
    va_list ap; va_start(ap, fmt); vsnprintf(text, sizeof(text), fmt, ap); va_end(ap);
    uint64_t ms = uptimeMs();
    snprintf(line, sizeof(line), "[%llu.%03llu] %s", ms / 1000, ms % 1000, text);
    if (!replaceLast) q->vendorRepeat = 0, q->lastVendorLogged = 0;
    owner->appendPortLog(line, replaceLast);
}

bool BE211BluetoothPort::setup(BE211BluetoothDiag *driver) {
    if (!init()) return false;
    q = static_cast<BTPortQueues *>(IOMalloc(sizeof(BTPortQueues)));
    if (!q) return false;
    bzero(q, sizeof(BTPortQueues));
    poll = thread_call_allocate_with_options([](thread_call_param_t a, thread_call_param_t) {
        static_cast<BE211BluetoothPort *>(a)->pollFired();
    }, this, THREAD_CALL_PRIORITY_KERNEL_HIGH, THREAD_CALL_OPTIONS_ONCE);
    if (!poll) return false;
    owner = driver; owner->retain();
    live = true;
    return true;
}

bool BE211BluetoothPort::start(IOService *provider) {
    if (!IOService::start(provider)) return false;
    // Not named "BLTH": on real Macs that is the ACPI device bluetoothd may use
    // for power control. bluetoothd already picks UART here from the board-id.
    nub = new IORS232SerialStreamSync;
    if (!nub || !nub->init(nullptr, this) || !nub->attach(this)) {
        if (nub) { nub->release(); nub = nullptr; }
        return false;
    }
    nub->setProperty(kIOTTYBaseNameKey, "BLTH");
    nub->setProperty(kIOTTYSuffixKey, "");
    registerService();
    nub->registerService();
    return true;
}

void BE211BluetoothPort::stop(IOService *provider) {
    if (nub) { nub->release(); nub = nullptr; }
    IOService::stop(provider);
}

void BE211BluetoothPort::free() {
    if (poll) { thread_call_cancel_wait(poll); thread_call_free(poll); poll = nullptr; }
    if (nub) { nub->release(); nub = nullptr; }
    if (q) { IOFree(q, sizeof(BTPortQueues)); q = nullptr; }
    if (owner) { owner->release(); owner = nullptr; }
    IOSerialDriverSync::free();
}

// Lock held. The controller is gone (sleep, error, be211ctl stop, driver stop).
void BE211BluetoothPort::deactivate(const char *why) {
    if (!live) return;
    live = false;
    if (owner->io) { owner->io->sink = nullptr; owner->io->sinkContext = nullptr; }
    state &= ~PD_S_ACTIVE;
    log(false, "port down: %s", why);
    publish();
    wake();
}

void BE211BluetoothPort::updateQueueState() {
    UInt32 s = state & ~kPortQueueBits;
    unsigned rx = q->rx.count, tx = q->tx.count;
    if (!rx) s |= PD_S_RXQ_EMPTY;
    if (rx <= BTPortQueues::RXSize / 4) s |= PD_S_RXQ_LOW_WATER;
    if (rx >= BTPortQueues::RXSize * 3 / 4) s |= PD_S_RXQ_HIGH_WATER;
    if (!q->rx.space()) s |= PD_S_RXQ_FULL;
    if (!tx) s |= PD_S_TXQ_EMPTY;
    if (tx <= BTPortQueues::TXSize / 4) s |= PD_S_TXQ_LOW_WATER;
    if (tx >= BTPortQueues::TXSize * 3 / 4) s |= PD_S_TXQ_HIGH_WATER;
    if (!q->tx.space()) s |= PD_S_TXQ_FULL;
    if (s != state) { state = s; wake(); }
}

// Same rule as Apple's serial drivers: return as soon as any bit in mask has
// the wanted value. Unless the caller watches PD_S_ACTIVE itself, the port
// going inactive ends the wait with kIOReturnIOError.
IOReturn BE211BluetoothPort::watchLocked(UInt32 *wanted, UInt32 mask) {
    UInt32 want = *wanted; bool autoActive = false;
    if (!(mask & (PD_S_ACQUIRED | PD_S_ACTIVE))) { want &= ~PD_S_ACTIVE; mask |= PD_S_ACTIVE; autoActive = true; }
    for (;;) {
        UInt32 found = (want ^ ~state) & mask;
        if (found) {
            *wanted = state;
            return (autoActive && (found & PD_S_ACTIVE)) ? kIOReturnIOError : kIOReturnSuccess;
        }
        int w = IOLockSleep(lk(), &state, THREAD_INTERRUPTIBLE);
        if (w == THREAD_INTERRUPTED) return kIOReturnAborted;
        if (w == THREAD_TIMED_OUT) return kIOReturnTimeout;
    }
}

void BE211BluetoothPort::count(BTPortQueues::Entry *table, unsigned &kinds, unsigned capacity, uint16_t code, bool vendor) {
    for (unsigned i = 0; i < kinds; i++) if (table[i].code == code) { ++table[i].count; return; }
    if (kinds < capacity) table[kinds++] = { code, uint16_t(vendor), 1 };
}

// Moves bytes from the TX ring into the H4 deframer until one frame is whole.
void BE211BluetoothPort::feed() {
    while (!q->ready && q->tx.count) {
        uint8_t b; q->tx.get(&b, 1);
        if (!q->have) {
            if (b == 1 || b == 2 || b == 3 || b == 5) { q->frame[0] = b; q->have = 1; continue; }
            if (q->badCaptured < sizeof(q->badCapture)) q->badCapture[q->badCaptured++] = b;
            if (!q->badBytes++) log(false, "bytes that are not H4 framing, first 0x%02x (see PortBadTXBytes)", b);
            continue;
        }
        q->frame[q->have++] = b;
        unsigned type = q->frame[0], header = (type == 1 || type == 3) ? 3 : 4;
        if (q->have == 1 + header) {
            unsigned length = (type == 1 || type == 3) ? q->frame[3]
                            : type == 2 ? (q->frame[3] | (q->frame[4] << 8))
                            : (q->frame[3] | ((q->frame[4] & 0x3f) << 8));
            q->need = 1 + header + length;
            if (q->need > BTWire::MaxFrame) {
                if (!q->oversizeFrames++) log(false, "frame type %u length %u is too long, dropped", type, length);
                resetDeframer(); continue;
            }
        }
        if (q->have > header && q->have == q->need) q->ready = true;
    }
}

static void hexBytes(const uint8_t *p, unsigned n, char *out, unsigned size) {
    unsigned used = 0; out[0] = 0;
    for (unsigned i = 0; i < n && used + 4 < size; i++) used += snprintf(out + used, size - used, i ? " %02x" : "%02x", p[i]);
}

// Broadcom vendor command: never sent to the Intel controller. Answered with
// a Command Complete whose return values have the length bluetoothd 15.8.2's
// own parsers read after the status byte (vsc/bcm/bcm_vsc.c, DIAG-6b):
//   0xfc79 Read Verbose Config Version Info: chip id, target id, build base
//          (2), build number (2) = 6 bytes. chip id = boot-arg be211bt_chip.
//   0xfcfe Read FW Info (1 parameter, the info type): info type echoed, one
//          more byte, then for type 4 ("current UHE mode") the value 2, the
//          only value bluetoothd accepts ("Bluetooth Controller in UHE mode"
//          otherwise, and init stops).
//   0xfc6e 8 bytes, 0xfc5a 4 bytes (Linux btbcm.c lengths).
//   anything else: 4 bytes, the first one echoing the first parameter byte
//          (most bcm_vsc.c parsers read 1 byte, the multiplexed ones a sub
//          opcode; extra bytes are never read and do no harm).
void BE211BluetoothPort::answerVendor(uint16_t op, const uint8_t *param, unsigned length) {
    ++q->vendorAnswered;
    count(q->commands, q->commandKinds, 64, op, true);
    uint8_t status = owner->vendorReply ? 0x01 : 0x00;
    uint8_t ret[8] = {};
    unsigned extra = 0;
    if (!status) {
        if (op == 0xfc79) {
            extra = 6; ret[0] = uint8_t(owner->vendorChip);
        } else if (op == 0xfcfe) {
            extra = 3; ret[0] = length ? param[0] : 0; ret[1] = 0x01; ret[2] = 0x02;
        } else if (op == 0xfc6e) {
            extra = 8;
        } else if (op == 0xfc5a) {
            extra = 4;
        } else {
            extra = 4; ret[0] = (length && op != 0xfc01) ? param[0] : 0;
        }
    }
    uint8_t ev[1 + 2 + 4 + 8] = {};
    ev[0] = 4; ev[1] = 0x0e; ev[2] = uint8_t(4 + extra);
    ev[3] = 1; ev[4] = uint8_t(op); ev[5] = uint8_t(op >> 8); ev[6] = status;
    for (unsigned i = 0; i < extra; i++) ev[7 + i] = ret[i];
    unsigned total = 7 + extra;
    if (q->rx.space() >= total) {
        q->rx.put(ev, total); q->rxBytes += total; ++q->rxFrames[4];
    } else ++q->rxDropped;
    // Log: opcode, length and the first parameter bytes. Write BD_ADDR (0xfc01)
    // and anything exactly 6 bytes long could be an address: never shown.
    if (!owner->portVerbose && noisyOpcode(op)) return;
    if (op == q->lastVendorLogged && q->vendorRepeat) {
        ++q->vendorRepeat;
        log(true, "vsc 0x%04x (%u B) answered here, status 0x%02x + %u B, x%u in a row", op, length, status, extra, q->vendorRepeat);
        q->lastVendorLogged = op;
        return;
    }
    char hex[40], back[40];
    if (op == 0xfc01 || length == 6) snprintf(hex, sizeof(hex), "hidden");
    else hexBytes(param, length < 8 ? length : 8, hex, sizeof(hex));
    if (extra) hexBytes(ret, extra, back, sizeof(back)); else snprintf(back, sizeof(back), "-");
    log(false, "vsc 0x%04x (%u B: %s%s) answered here, status 0x%02x, returns %s", op, length, hex, length > 8 && op != 0xfc01 ? " ..." : "", status, back);
    q->lastVendorLogged = op; q->vendorRepeat = 1;
}

// Returns true when the frame was taken (sent, or answered here).
bool BE211BluetoothPort::sendFrame() {
    auto hci = owner->hci;
    const uint8_t *f = q->frame; unsigned n = q->need;
    if (f[0] == 1) {
        uint16_t op = uint16_t(f[1] | (f[2] << 8));
        if ((op >> 10) == 0x3f) { answerVendor(op, f + 4, f[3]); return true; }
        if (!q->logged) {
            q->logged = true;
            count(q->commands, q->commandKinds, 64, op, false);
            if (owner->portVerbose || !noisyOpcode(op))
                log(false, "cmd 0x%04x (%u B) -> controller", op, unsigned(f[3]));
        }
    }
    if (!hci->txDone || hci->standardResetPending) { ++q->busyWaits; return false; }
    if (!hci->raw(f, n)) {
        if (hci->error) fatal(hci->error);
        else ++q->busyWaits;
        return false;
    }
    q->txBytes += n; if (f[0] <= 5) ++q->txFrames[f[0]];
    if (f[0] == 2) {
        // ACL from bluetoothd: count packets in the controller and gaps in the
        // stream (A2DP sends every few ms; a long gap is a stall on the Mac side).
        uint64_t now = uptimeMs();
        if (q->lastAclTxMs) {
            uint64_t gap = now - q->lastAclTxMs;
            if (gap >= 40 && gap < 1000) {
                ++q->aclGaps40;
                if (gap >= 100) {
                    ++q->aclGaps100;
                    // How long this packet sat in the port before going out. Long:
                    // the port held it (our poll or a busy controller). Short:
                    // bluetoothd itself wrote nothing during the gap.
                    uint64_t waited = q->pendingSinceMs && now >= q->pendingSinceMs ? now - q->pendingSinceMs : 0;
                    if (waited >= 20) {
                        ++q->aclGapsPort;
                        if (waited > q->aclPortWaitMaxMs) q->aclPortWaitMaxMs = unsigned(waited);
                    } else ++q->aclGapsHost;
                    log(false, "acl tx gap %llu ms (in controller %d/%u, waited in port %llu ms: %s)", gap,
                        q->aclInFlight, q->aclBuffers, waited, waited >= 20 ? "port" : "bluetoothd");
                }
                if (gap > q->aclGapMaxMs) q->aclGapMaxMs = unsigned(gap);
            }
        }
        q->lastAclTxMs = now;
        if (q->tx.count) q->pendingSinceMs = now;   // the rest arrived no later than now
        ++q->aclInFlight;
        if (unsigned(q->aclInFlight) > q->aclInFlightMax) q->aclInFlightMax = unsigned(q->aclInFlight);
        if (q->aclBuffers && unsigned(q->aclInFlight) >= q->aclBuffers) ++q->aclCreditFull;
    }
    return true;
}

void BE211BluetoothPort::fatal(const char *why) {
    char text[96]; snprintf(text, sizeof(text), "port-mode-HCI-error: %s", why);
    log(false, "controller error: %s", why);
    owner->setProperty("HCIError", why);
    owner->leaveLive(text);    // calls deactivate(); live is false afterwards
}

// Lock held: collect controller packets, then send what bluetoothd wrote.
void BE211BluetoothPort::drain() {
    for (unsigned i = 0; live && i < 64; i++) {
        if (!owner->hci->consume()) { fatal(owner->hci->error ? owner->hci->error : "consume-failed"); return; }
        feed();
        if (!q->ready) break;
        if (!sendFrame()) break;
        resetDeframer();
    }
    if (live) updateQueueState();
}

void BE211BluetoothPort::armPoll() {
    uint64_t deadline = 0;
    clock_interval_to_deadline(1, kMillisecondScale, &deadline);
    // Kernel-high thread call (see setup): the timer is held to the tightest
    // timing the public KPI offers, so the 1 ms poll drifts less under load.
    thread_call_enter_delayed(poll, deadline);
}

void BE211BluetoothPort::pollFired() {
    bool publishNow = false;
    IOLockLock(lk());
    if (live && (state & PD_S_ACQUIRED)) {
        drain();
        publishNow = ++ticks % 1000 == 0;
        if (live && (state & PD_S_ACQUIRED)) armPoll();
    }
    IOLockUnlock(lk());
    // Counters go to the registry outside the port lock, so building the
    // property arrays never holds up the data path.
    if (publishNow) publish();
}

// Lock held. Controller packet -> H4 bytes for bluetoothd.
void BE211BluetoothPort::deliver(unsigned type, const volatile uint8_t *p, unsigned n) {
    if (!(state & PD_S_ACQUIRED)) return;   // nobody has the port open: drop
    if (type == 4 && n >= 2) {
        uint8_t code = p[0];
        count(q->events, q->eventKinds, 48, code, false);
        if (code == 0x0e && n >= 6) {
            uint16_t op = uint16_t(p[3] | (p[4] << 8));
            if (owner->portVerbose || !noisyOpcode(op))
                log(false, "  <- complete 0x%04x status 0x%02x", unsigned(op), unsigned(p[5]));
            if (op == 0x1005 && p[5] == 0 && n >= 11) q->aclBuffers = unsigned(p[9] | (p[10] << 8));
        } else if (code == 0x13 && n >= 3) {
            // Number Of Completed Packets: handle (2) + count (2) per entry.
            unsigned handles = p[2];
            for (unsigned i = 0; i < handles && 3 + 4 * i + 3 < n; i++) {
                unsigned done = unsigned(p[3 + 4 * i + 2] | (p[3 + 4 * i + 3] << 8));
                q->completedPackets += done;
                q->aclInFlight -= int(done);
                if (q->aclInFlight < 0) q->aclInFlight = 0;
            }
        } else if (code == 0x05 && n >= 6)
            log(false, "  <- disconnected, reason 0x%02x", unsigned(p[5]));
        else if (code == 0x11)
            log(false, "  <- flush occurred");
        else if (code == 0x0f && n >= 6)
            log(false, "  <- status 0x%04x status 0x%02x", unsigned(p[4] | (p[5] << 8)), unsigned(p[2]));
        else if (code == 0x10 && n >= 3)
            log(false, "  <- hardware error 0x%02x", unsigned(p[2]));
        else if (code == 0xff && n >= 3)
            log(false, "  <- vendor event, sub 0x%02x, %u B", unsigned(p[2]), n);
    }
    // Read Local Version answer: event 0x0e, len 12, ncmd, op 0x1001, status,
    // hci ver, hci rev (2), lmp ver, manufacturer (2), lmp subversion (2).
    // The values are logged (version numbers only, no address), and rewritten
    // when be211bt_lv=1.
    uint8_t lv[14];
    bool useLocal = false;
    if (type == 4 && n == 14 && p[0] == 0x0e && p[3] == 0x01 && p[4] == 0x10 && p[5] == 0) {
        for (unsigned i = 0; i < 14; i++) lv[i] = p[i];
        auto o = owner;
        log(false, "     version: hci 0x%02x rev 0x%04x lmp 0x%02x mfr 0x%04x subver 0x%04x",
            lv[6], unsigned(lv[7] | (lv[8] << 8)), lv[9], unsigned(lv[10] | (lv[11] << 8)), unsigned(lv[12] | (lv[13] << 8)));
        if (o->lvRewrite) {
            if (o->lvHciVer <= 0xff) lv[6] = uint8_t(o->lvHciVer);
            if (o->lvHciRev <= 0xffff) { lv[7] = uint8_t(o->lvHciRev); lv[8] = uint8_t(o->lvHciRev >> 8); }
            if (o->lvLmpVer <= 0xff) lv[9] = uint8_t(o->lvLmpVer);
            if (o->lvMfr <= 0xffff) { lv[10] = uint8_t(o->lvMfr); lv[11] = uint8_t(o->lvMfr >> 8); }
            if (o->lvSubver <= 0xffff) { lv[12] = uint8_t(o->lvSubver); lv[13] = uint8_t(o->lvSubver >> 8); }
            log(false, "     sent as: hci 0x%02x rev 0x%04x lmp 0x%02x mfr 0x%04x subver 0x%04x",
                lv[6], unsigned(lv[7] | (lv[8] << 8)), lv[9], unsigned(lv[10] | (lv[11] << 8)), unsigned(lv[12] | (lv[13] << 8)));
            useLocal = true;
        }
    }
    if (q->rx.space() < n + 1) {
        if (!q->rxDropped++) log(false, "bluetoothd is not reading: packets dropped");
        return;
    }
    uint8_t t = uint8_t(type);
    q->rx.put(&t, 1);
    if (useLocal) q->rx.put(lv, n); else q->rx.putVolatile(p, n);
    q->rxBytes += n + 1; if (type <= 5) ++q->rxFrames[type];
    updateQueueState();
}

void BE211BluetoothPort::publish() {
    auto o = owner;
    o->num("PortOpenCount", opens); o->num("PortBaudRate", baud); o->num("PortBaudChanges", baudChanges);
    o->num("PortTXBytes", q->txBytes, 64); o->num("PortRXBytes", q->rxBytes, 64);
    o->num("PortTXCommands", q->txFrames[1]); o->num("PortTXACL", q->txFrames[2]);
    o->num("PortTXSCO", q->txFrames[3]); o->num("PortTXISO", q->txFrames[5]);
    o->num("PortRXEvents", q->rxFrames[4]); o->num("PortRXACL", q->rxFrames[2]);
    o->num("PortRXSCO", q->rxFrames[3]); o->num("PortRXISO", q->rxFrames[5]);
    o->num("PortVendorAnswered", q->vendorAnswered); o->num("PortRXDropped", q->rxDropped);
    o->num("PortBadTXByteCount", q->badBytes); o->num("PortOversizeFrames", q->oversizeFrames);
    o->num("PortBusyWaits", q->busyWaits);
    o->num("PortACLBuffers", q->aclBuffers); o->num("PortACLInControllerMax", q->aclInFlightMax);
    o->num("PortACLCreditFull", q->aclCreditFull); o->num("PortCompletedPackets", q->completedPackets);
    o->num("PortACLGaps40ms", q->aclGaps40); o->num("PortACLGaps100ms", q->aclGaps100);
    o->num("PortACLGapMaxMs", q->aclGapMaxMs);
    o->num("PortACLGapsBluetoothd", q->aclGapsHost); o->num("PortACLGapsPort", q->aclGapsPort);
    o->num("PortACLPortWaitMaxMs", q->aclPortWaitMaxMs);
    if (q->badCaptured) o->setProperty("PortBadTXBytes", q->badCapture, q->badCaptured);
    if (auto list = OSArray::withCapacity(q->commandKinds)) {
        for (unsigned i = 0; i < q->commandKinds; i++) {
            char t[48]; auto &e = q->commands[i];
            snprintf(t, sizeof(t), "0x%04x x%u%s", e.code, e.count, e.vendor ? " (vendor, answered here)" : "");
            if (auto s = OSString::withCString(t)) { list->setObject(s); s->release(); }
        }
        o->setProperty("PortCommandSummary", list); list->release();
    }
    if (auto list = OSArray::withCapacity(q->eventKinds)) {
        for (unsigned i = 0; i < q->eventKinds; i++) {
            char t[24]; snprintf(t, sizeof(t), "0x%02x x%u", q->events[i].code, q->events[i].count);
            if (auto s = OSString::withCString(t)) { list->setObject(s); s->release(); }
        }
        o->setProperty("PortEventSummary", list); list->release();
    }
    if (q->unknownEventCount) o->setProperty("PortUnknownSerialEvents", q->unknownEvents, q->unknownEventCount * 4);
}

IOReturn BE211BluetoothPort::acquirePort(bool sleep, void *) {
    IOLockLock(lk());
    IOReturn r = kIOReturnSuccess;
    while (live && (state & PD_S_ACQUIRED)) {
        if (!sleep) { r = kIOReturnExclusiveAccess; break; }
        int w = IOLockSleep(lk(), &state, THREAD_INTERRUPTIBLE);
        if (w == THREAD_INTERRUPTED) { r = kIOReturnAborted; break; }
    }
    if (r == kIOReturnSuccess && !live) r = kIOReturnNotOpen;
    if (r == kIOReturnSuccess) {
        // Drop whatever the controller sent while nobody had the port open.
        if (!owner->hci->consume()) { fatal(owner->hci->error ? owner->hci->error : "consume-failed"); r = kIOReturnNotOpen; }
    }
    if (r == kIOReturnSuccess) {
        q->rx.clear(); q->tx.clear(); resetDeframer();
        state = PD_S_ACQUIRED | kPortLinesIn;
        updateQueueState();
        ++opens; openedAt = uptimeMs(); ticks = 0;
        owner->setProperty("PortState", "open");
        log(false, "port opened (#%u)", opens);
        armPoll();
    }
    IOLockUnlock(lk());
    return r;
}

IOReturn BE211BluetoothPort::releasePort(void *) {
    IOLockLock(lk());
    IOReturn r = kIOReturnSuccess;
    if (!(state & PD_S_ACQUIRED)) r = kIOReturnNotOpen;
    else {
        uint64_t ms = uptimeMs() - openedAt;
        log(false, "port closed after %llu.%03llu s", ms / 1000, ms % 1000);
        state = 0;
        q->rx.clear(); q->tx.clear(); resetDeframer();
        if (live) owner->setProperty("PortState", "closed (waiting for bluetoothd)");
        publish();
        wake();
    }
    IOLockUnlock(lk());
    return r;
}

IOReturn BE211BluetoothPort::setState(UInt32 newState, UInt32 mask, void *) {
    IOLockLock(lk());
    IOReturn r = kIOReturnSuccess;
    if (!(state & PD_S_ACQUIRED)) r = kIOReturnNotOpen;
    else {
        // Acquired/active and the queue bits are ours; input lines stay asserted.
        mask &= ~(PD_S_ACQUIRED | PD_S_ACTIVE | kPortQueueBits | kPortLinesIn);
        UInt32 s = (state & ~mask) | (newState & mask);
        if (s != state) { state = s; wake(); }
    }
    IOLockUnlock(lk());
    return r;
}

UInt32 BE211BluetoothPort::getState(void *) {
    IOLockLock(lk());
    UInt32 s = state;
    IOLockUnlock(lk());
    return s;
}

IOReturn BE211BluetoothPort::watchState(UInt32 *wanted, UInt32 mask, void *) {
    if (!wanted) return kIOReturnBadArgument;
    if (!mask) return kIOReturnSuccess;
    IOLockLock(lk());
    IOReturn r = watchLocked(wanted, mask);
    IOLockUnlock(lk());
    return r;
}

UInt32 BE211BluetoothPort::nextEvent(void *) { return PD_E_EOQ; }

IOReturn BE211BluetoothPort::executeEvent(UInt32 event, UInt32 data, void *) {
    IOLockLock(lk());
    IOReturn r = kIOReturnSuccess;
    switch (event) {
    case PD_E_ACTIVE:
        if (data) {
            if (!live || !(state & PD_S_ACQUIRED)) r = kIOReturnNotOpen;
            else if (!(state & PD_S_ACTIVE)) { state |= PD_S_ACTIVE; wake(); }
        } else if (state & PD_S_ACTIVE) { state &= ~PD_S_ACTIVE; wake(); }
        break;
    case PD_E_DATA_RATE: case PD_E_RX_DATA_RATE:
        if ((data >> 1) != baud) { baud = data >> 1; ++baudChanges; log(false, "baud %u", baud); }
        break;
    case PD_E_DATA_SIZE: case PD_E_RX_DATA_SIZE: dataSize = data >> 1; break;
    case PD_E_DATA_INTEGRITY: case PD_E_RX_DATA_INTEGRITY: parity = data; break;
    case PD_RS232_E_STOP_BITS: case PD_RS232_E_RX_STOP_BITS: stopBits = data >> 1; break;
    case PD_E_FLOW_CONTROL: flow = data; break;
    case PD_E_DATA_LATENCY: latency = data; break;
    case PD_E_TXQ_FLUSH: q->tx.clear(); resetDeframer(); updateQueueState(); break;
    case PD_E_RXQ_FLUSH: q->rx.clear(); updateQueueState(); break;
    case PD_RS232_E_LINE_BREAK: log(false, "line break %s", data ? "on" : "off"); break;
    case PD_E_TXQ_SIZE: case PD_E_RXQ_SIZE: case PD_E_TXQ_LOW_WATER: case PD_E_RXQ_LOW_WATER:
    case PD_E_TXQ_HIGH_WATER: case PD_E_RXQ_HIGH_WATER: case PD_E_DELAY: case PD_E_EXTERNAL_CLOCK_MODE:
    case PD_RS232_E_XON_BYTE: case PD_RS232_E_XOFF_BYTE: case PD_RS232_E_MIN_LATENCY:
        break;   // accepted; the queues keep their own sizes
    default: {
        // Accept anything else so tcsetattr never fails, but record it once.
        bool seen = false;
        for (unsigned i = 0; i < q->unknownEventCount; i++) seen = seen || q->unknownEvents[i] == event;
        if (!seen && q->unknownEventCount < 4) { q->unknownEvents[q->unknownEventCount++] = event; log(false, "serial event 0x%x accepted", unsigned(event)); }
        break;
    }
    }
    IOLockUnlock(lk());
    return r;
}

IOReturn BE211BluetoothPort::requestEvent(UInt32 event, UInt32 *data, void *) {
    if (!data) return kIOReturnBadArgument;
    IOLockLock(lk());
    switch (event) {
    case PD_E_ACTIVE: *data = (state & PD_S_ACTIVE) ? 1 : 0; break;
    case PD_E_DATA_RATE: case PD_E_RX_DATA_RATE: *data = baud << 1; break;
    case PD_E_DATA_SIZE: case PD_E_RX_DATA_SIZE: *data = dataSize << 1; break;
    case PD_E_DATA_INTEGRITY: case PD_E_RX_DATA_INTEGRITY: *data = parity; break;
    case PD_RS232_E_STOP_BITS: case PD_RS232_E_RX_STOP_BITS: *data = stopBits << 1; break;
    case PD_E_FLOW_CONTROL: *data = flow; break;
    case PD_E_DATA_LATENCY: *data = latency; break;
    case PD_E_TXQ_SIZE: *data = BTPortQueues::TXSize; break;
    case PD_E_RXQ_SIZE: *data = BTPortQueues::RXSize; break;
    case PD_E_TXQ_LOW_WATER: *data = BTPortQueues::TXSize / 4; break;
    case PD_E_RXQ_LOW_WATER: *data = BTPortQueues::RXSize / 4; break;
    case PD_E_TXQ_HIGH_WATER: *data = BTPortQueues::TXSize * 3 / 4; break;
    case PD_E_RXQ_HIGH_WATER: *data = BTPortQueues::RXSize * 3 / 4; break;
    case PD_E_TXQ_AVAILABLE: *data = q->tx.space(); break;
    case PD_E_RXQ_AVAILABLE: *data = q->rx.count; break;
    default: *data = 0; break;
    }
    IOLockUnlock(lk());
    return kIOReturnSuccess;
}

IOReturn BE211BluetoothPort::enqueueEvent(UInt32 event, UInt32 data, bool, void *refCon) {
    return executeEvent(event, data, refCon);
}

IOReturn BE211BluetoothPort::dequeueEvent(UInt32 *event, UInt32 *data, bool, void *) {
    if (event) *event = PD_E_EOQ;
    if (data) *data = 0;
    return kIOReturnSuccess;
}

IOReturn BE211BluetoothPort::enqueueData(UInt8 *buffer, UInt32 size, UInt32 *count, bool sleep, void *) {
    if (!count || (!buffer && size)) return kIOReturnBadArgument;
    *count = 0;
    IOLockLock(lk());
    IOReturn r = kIOReturnSuccess;
    if (!live || !(state & PD_S_ACTIVE)) r = kIOReturnNotOpen;
    else {
        if (!q->tx.count && !q->have) q->pendingSinceMs = uptimeMs();
        *count = q->tx.put(buffer, size);
        drain();
        while (r == kIOReturnSuccess && *count < size && sleep) {
            UInt32 want = PD_S_TXQ_LOW_WATER;
            r = watchLocked(&want, PD_S_TXQ_LOW_WATER);
            if (r == kIOReturnSuccess && live) { *count += q->tx.put(buffer + *count, size - *count); drain(); }
        }
    }
    IOLockUnlock(lk());
    return r;
}

IOReturn BE211BluetoothPort::dequeueData(UInt8 *buffer, UInt32 size, UInt32 *count, UInt32 min, void *) {
    if (!count || (!buffer && size)) return kIOReturnBadArgument;
    *count = 0;
    IOLockLock(lk());
    IOReturn r = kIOReturnSuccess;
    if (!(state & PD_S_ACTIVE)) r = kIOReturnNotOpen;
    else for (;;) {
        *count += q->rx.get(buffer + *count, size - *count);
        updateQueueState();
        if (*count >= min || *count >= size) break;
        UInt32 want = 0;
        r = watchLocked(&want, PD_S_RXQ_EMPTY);   // wait until something arrives
        if (r != kIOReturnSuccess) break;
    }
    IOLockUnlock(lk());
    return r;
}

// Lock held. The controller is up in operational firmware; offer it to bluetoothd.
void BE211BluetoothDiag::enterPort() {
    auto p = io && hci ? new BE211BluetoothPort : nullptr;
    if (!p || !p->setup(this)) {
        if (p) { p->live = false; p->release(); }
        liveState = LiveNotStarted; phase("DiagPhase", "port-setup-failed"); shutdownController(); return;
    }
    port = p;
    liveState = LivePort;
    io->sinkContext = p; io->sink = &BE211BluetoothPort::sink;
    if (!p->attach(this)) {
        io->sink = nullptr; io->sinkContext = nullptr; p->live = false; port = nullptr; p->release();
        liveState = LiveNotStarted; phase("DiagPhase", "port-attach-failed"); shutdownController(); return;
    }
    if (!p->start(this)) {
        io->sink = nullptr; io->sinkContext = nullptr; p->live = false; port = nullptr;
        p->detach(this); p->release();
        liveState = LiveNotStarted; phase("DiagPhase", "port-start-failed"); shutdownController(); return;
    }
    num("PortVendorReplyMode", vendorReply);
    num("PortVendorChipID", vendorChip);
    num("PortLocalVersionRewrite", lvRewrite ? 1 : 0);
    setProperty("PortState", "waiting for bluetoothd");
    setProperty("LiveMode", true);
    phase("DiagPhase", "port (/dev/cu.BLTH for bluetoothd)");
    p->log(false, "port ready: /dev/cu.BLTH, vendor commands answered with status 0x%02x", vendorReply ? 1 : 0);
}

// Lock held, from leaveLive(). The port object stays until portTeardownFired().
void BE211BluetoothDiag::portDown(const char *why) {
    if (port) port->deactivate(why);
    char text[96]; snprintf(text, sizeof(text), "down: %s", why);
    setProperty("PortState", text);
    if (portTeardown && !stopping) thread_call_enter(portTeardown);
}

// Without the lock: terminating the port calls back into IOSerialBSDClient,
// which calls the port, which takes the lock.
void BE211BluetoothDiag::portTeardownFired() {
    if (!lock) return;
    IOLockLock(lock);
    auto p = port; port = nullptr;
    IOLockUnlock(lock);
    if (p) { p->terminate(); p->release(); }
}
