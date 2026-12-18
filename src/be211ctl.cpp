// SPDX-License-Identifier: GPL-2.0-or-later
//
// be211ctl: talks to BE211BluetoothDiag in live mode (boot-arg be211bt_stage=4).
// In port mode (be211bt_stage=5) only status and stop make sense.
//
//   sudo ./be211ctl status   show the driver state
//   sudo ./be211ctl test     HCI round trips, HCI Reset, inquiry, LE scan, then stop
//   sudo ./be211ctl stop     reset the controller and leave live mode
//
// It prints counts only. Bluetooth addresses (ours and other devices') are
// never printed.

#include <IOKit/IOKitLib.h>
#include <IOKit/pwr_mgt/IOPMLib.h>
#include <CoreFoundation/CoreFoundation.h>
#include <unistd.h>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

using Clock = std::chrono::steady_clock;
typedef std::vector<uint8_t> Bytes;

static const char *stateName(uint64_t s) {
    switch (s) {
    case 0: return "waiting (firmware not booted yet)";
    case 1: return "live";
    case 2: return "stopped";
    case 3: return "not live (boot without be211bt_stage=4, or firmware boot failed: check ioreg FirmwarePhase)";
    case 4: return "port mode: /dev/cu.BLTH belongs to bluetoothd (be211bt_stage=5); \"sudo ./be211ctl stop\" resets the controller";
    }
    return "unknown";
}

struct Status { uint64_t api, state, queued, dropped, commands, events, error; };

struct Driver {
    io_connect_t conn = 0;
    // Counters filled while packets arrive.
    unsigned packets = 0, events = 0, acl = 0, vendor = 0;
    unsigned leReports = 0, inquiryResults = 0;
    bool inquiryComplete = false;
    std::set<std::string> leDevices, classicDevices;   // kept in memory only, never printed

    ~Driver() { if (conn) IOServiceClose(conn); }

    bool open(unsigned waitSeconds) {
        io_service_t service = 0;
        auto end = Clock::now() + std::chrono::seconds(waitSeconds);
        while (!service) {
            service = IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching("BE211BluetoothDiag"));
            if (service || Clock::now() > end) break;
            usleep(200000);
        }
        if (!service) return false;
        kern_return_t k = IOServiceOpen(service, mach_task_self(), 0, &conn);
        IOObjectRelease(service);
        if (k) throw std::runtime_error("cannot open the driver (0x" + hex32(k) + "); another be211ctl may be running");
        return true;
    }
    static std::string hex32(uint32_t v) { char b[16]; snprintf(b, sizeof b, "%08x", v); return b; }

    Status status() {
        uint64_t s[7] = {}; uint32_t n = 7;
        kern_return_t k = IOConnectCallScalarMethod(conn, 0, nullptr, 0, s, &n);
        if (k || n != 7 || s[0] != 1) throw std::runtime_error("status call failed (0x" + hex32(k) + ")");
        return Status{s[0], s[1], s[2], s[3], s[4], s[5], s[6]};
    }

    static std::string key(const uint8_t *a) { return std::string(reinterpret_cast<const char *>(a), 6); }

    void account(const Bytes &p) {
        ++packets;
        if (p.empty()) return;
        if (p[0] == 2) { ++acl; return; }
        if (p[0] != 4 || p.size() < 3) return;
        ++events;
        uint8_t code = p[1];
        if (code == 0xff) ++vendor;
        if (code == 0x01) inquiryComplete = true;
        if (code == 0x02 && p.size() >= 4) {               // Inquiry Result
            unsigned num = p[3];
            for (unsigned i = 0; i < num && 4 + 6 * (i + 1) <= p.size(); i++) classicDevices.insert(key(&p[4 + 6 * i]));
            inquiryResults += num;
        }
        if (code == 0x22 && p.size() >= 4) {               // Inquiry Result with RSSI
            unsigned num = p[3];
            for (unsigned i = 0; i < num && 4 + 14 * (i + 1) <= p.size(); i++) classicDevices.insert(key(&p[4 + 14 * i]));
            inquiryResults += num;
        }
        if (code == 0x2f && p.size() >= 10) {              // Extended Inquiry Result
            classicDevices.insert(key(&p[4])); inquiryResults += 1;
        }
        if (code == 0x3e && p.size() >= 5 && p[3] == 0x02) {   // LE Advertising Report
            unsigned num = p[4], o = 5;
            for (unsigned i = 0; i < num && o + 9 <= p.size(); i++) {
                leDevices.insert(key(&p[o + 2]));
                unsigned dataLen = p[o + 8];
                o += 9 + dataLen + 1;
                ++leReports;
            }
        }
    }

    bool receive(Bytes &out) {
        uint8_t buf[2048]; size_t n = sizeof buf;
        kern_return_t k = IOConnectCallStructMethod(conn, 2, nullptr, 0, buf, &n);
        if (k == kIOReturnNotReady) throw std::runtime_error("driver left live mode");
        if (k) throw std::runtime_error("receive failed (0x" + hex32(k) + "), see ioreg HCIError");
        if (!n) return false;
        out.assign(buf, buf + n); account(out); return true;
    }

    void drainFor(unsigned ms) {
        auto end = Clock::now() + std::chrono::milliseconds(ms);
        Bytes p;
        while (Clock::now() < end) { while (receive(p)) {} usleep(5000); }
    }

    void send(const Bytes &frame) {
        auto end = Clock::now() + std::chrono::seconds(5);
        Bytes p;
        for (;;) {
            kern_return_t k = IOConnectCallStructMethod(conn, 1, frame.data(), frame.size(), nullptr, nullptr);
            if (!k) return;
            if (k != kIOReturnBusy) throw std::runtime_error("send failed (0x" + hex32(k) + "), see ioreg HCIError");
            if (Clock::now() > end) throw std::runtime_error("controller stayed busy for 5 s");
            while (receive(p)) {}
            usleep(2000);
        }
    }

    // Sends one HCI command and waits for its Command Complete or Command Status.
    // Returns the status byte; fills 'reply' with the whole event.
    unsigned command(uint16_t op, const Bytes &params, Bytes *reply = nullptr, unsigned timeoutMs = 3000) {
        Bytes f = {1, uint8_t(op), uint8_t(op >> 8), uint8_t(params.size())};
        f.insert(f.end(), params.begin(), params.end());
        send(f);
        auto end = Clock::now() + std::chrono::milliseconds(timeoutMs);
        Bytes p;
        while (Clock::now() < end) {
            while (receive(p)) {
                if (p.size() >= 7 && p[0] == 4 && p[1] == 0x0e && (unsigned(p[4]) | (unsigned(p[5]) << 8)) == op) {
                    if (reply) *reply = p; return p[6];
                }
                if (p.size() >= 7 && p[0] == 4 && p[1] == 0x0f && (unsigned(p[5]) | (unsigned(p[6]) << 8)) == op) {
                    if (reply) *reply = p; return p[3];
                }
            }
            usleep(2000);
        }
        char b[64]; snprintf(b, sizeof b, "no reply to opcode 0x%04x within %u ms", op, timeoutMs);
        throw std::runtime_error(b);
    }

    void require(const char *what, uint16_t op, const Bytes &params, Bytes *reply = nullptr, unsigned timeoutMs = 3000) {
        unsigned s = command(op, params, reply, timeoutMs);
        if (s) { char b[96]; snprintf(b, sizeof b, "%s: HCI status 0x%02x", what, s); throw std::runtime_error(b); }
    }

    bool stop() {
        if (!conn) return false;
        if (IOConnectCallScalarMethod(conn, 3, nullptr, 0, nullptr, nullptr)) return false;
        try { return status().state == 2; } catch (...) { return false; }
    }
};

static void hexline(const char *label, const Bytes &p) {
    printf("%s", label);
    for (uint8_t b : p) printf("%02x", b);
    printf("\n");
}

static int runTest(Driver &d) {
    IOPMAssertionID assertion = 0;
    IOPMAssertionCreateWithName(kIOPMAssertionTypePreventUserIdleSystemSleep, kIOPMAssertionLevelOn,
                                CFSTR("be211ctl live Bluetooth test"), &assertion);
    printf("Waiting for live mode (the driver boots the firmware be211bt_delay seconds after startup)...\n");
    Status s = d.status();
    for (unsigned i = 0; i < 1500 && s.state == 0; i++) { usleep(200000); s = d.status(); }
    if (s.state != 1) {
        printf("FAIL driver state: %s\n", stateName(s.state));
        if (assertion) IOPMAssertionRelease(assertion);
        return 2;
    }
    bool ok = false; std::string step = "start", error;
    try {
        Bytes r;
        step = "1 round trips";
        for (unsigned i = 0; i < 40; i++) d.require(i & 1 ? "Read Local Supported Commands" : "Read Local Version",
                                                     i & 1 ? 0x1002 : 0x1001, {});
        printf("PASS 1 round trips: 40 commands (Read Local Version / Supported Commands)\n");

        step = "2 features";
        d.require("Read Local Supported Features", 0x1003, {}, &r);
        bool le = r.size() >= 15 && (r[7 + 4] & 0x40);
        printf("PASS 2 features: LE %s, BR/EDR %s\n", le ? "yes" : "no",
               (r.size() >= 15 && (r[7 + 4] & 0x20)) ? "not supported" : "yes");

        step = "3 HCI Reset";
        auto t0 = Clock::now();
        d.require("HCI Reset", 0x0c03, {}, nullptr, 8000);
        auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t0).count();
        d.require("Read Local Version after reset", 0x1001, {}, &r);
        printf("PASS 3 HCI Reset: %lld ms, controller answers afterwards\n", (long long)ms);
        hexline("     Read Local Version: ", r);

        step = "4 event masks";
        d.require("Set Event Mask", 0x0c01, {0xff, 0xff, 0xff, 0xff, 0xff, 0x1f, 0x00, 0x20});
        d.require("LE Set Event Mask", 0x2001, {0x1f, 0, 0, 0, 0, 0, 0, 0});
        d.require("Write Inquiry Mode", 0x0c45, {2});
        printf("PASS 4 event masks\n");

        step = "5 inquiry";
        d.require("Inquiry", 0x0401, {0x33, 0x8b, 0x9e, 4, 0});   // GIAC, 5.12 s, unlimited
        auto end = Clock::now() + std::chrono::seconds(8);
        Bytes p;
        while (Clock::now() < end && !d.inquiryComplete) { while (d.receive(p)) {} usleep(5000); }
        if (!d.inquiryComplete) d.command(0x0402, {});            // Inquiry Cancel
        printf("%s 5 inquiry: %u results, %zu devices, %s\n", d.inquiryComplete ? "PASS" : "WARN",
               d.inquiryResults, d.classicDevices.size(), d.inquiryComplete ? "completed" : "no Inquiry Complete event");

        step = "6 LE scan";
        // Passive scan: the controller only listens, it sends nothing.
        d.require("LE Set Scan Parameters", 0x200b, {0x00, 0x10, 0x00, 0x10, 0x00, 0x00, 0x00});
        d.require("LE Set Scan Enable", 0x200c, {0x01, 0x00});
        d.drainFor(8000);
        d.require("LE Set Scan Disable", 0x200c, {0x00, 0x00});
        printf("%s 6 LE scan (8 s passive): %u reports, %zu devices\n", d.leReports ? "PASS" : "WARN",
               d.leReports, d.leDevices.size());
        ok = true;
    } catch (const std::exception &e) { error = e.what(); }

    Status end{};
    try { end = d.status(); } catch (...) {}
    bool stopped = d.stop();
    if (!ok) printf("FAIL step %s: %s\n", step.c_str(), error.c_str());
    printf("packets %u (events %u, vendor %u, ACL %u), kernel dropped %llu, HCI error flag %llu\n",
           d.packets, d.events, d.vendor, d.acl, (unsigned long long)end.dropped, (unsigned long long)end.error);
    printf("controller reset and released: %s\n", stopped ? "yes" : "NO (check ioreg ShutdownVerified)");
    printf("%s\n", ok ? "RESULT PASS" : "RESULT FAIL");
    if (assertion) IOPMAssertionRelease(assertion);
    return ok ? 0 : 2;
}

int main(int argc, char **argv) {
    if (argc != 2) { fprintf(stderr, "usage: sudo %s status|test|stop\n", argv[0]); return 1; }
    std::string cmd = argv[1];
    if (cmd != "status" && cmd != "test" && cmd != "stop") { fprintf(stderr, "usage: sudo %s status|test|stop\n", argv[0]); return 1; }
    if (geteuid() != 0) { fprintf(stderr, "Run with sudo: the driver only accepts administrator connections.\n"); return 1; }
    try {
        Driver d;
        if (!d.open(cmd == "test" ? 300 : 5)) { printf("BE211BluetoothDiag is not loaded.\n"); return 2; }
        if (cmd == "status") {
            Status s = d.status();
            printf("state: %s\nqueued packets: %llu, dropped: %llu, HCI commands: %llu, events: %llu, error flag: %llu\n",
                   stateName(s.state), (unsigned long long)s.queued, (unsigned long long)s.dropped,
                   (unsigned long long)s.commands, (unsigned long long)s.events, (unsigned long long)s.error);
            return 0;
        }
        if (cmd == "stop") { bool ok = d.stop(); printf("stop: %s\n", ok ? "controller reset and released" : "not live or failed"); return ok ? 0 : 2; }
        return runTest(d);
    } catch (const std::exception &e) {
        printf("FAIL %s\n", e.what());
        return 2;
    }
}
