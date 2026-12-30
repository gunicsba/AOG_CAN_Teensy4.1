/* zCanHub.ino - the ISO-Bus (CAN2) over TCP for up to 3 programs, e.g. a virtual terminal and a task controller.
   AOG_CAN_Teensy4.1, 2026. Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// Off by default, switched on on the web page (Tractor & GPS), EEPROM 205. Ports 30000, 30001 and 30002, one
// program per port. A new connection takes the place of the old one on its port (a program that reconnects), so two
// programs on the same port keep pushing each other out.
// Protocol: Proemion's CANlink byte commands (https://docs.proemion.com/docs/byte_command/), as in
// github.com/gunicsba/AgIsoAuxInputs and can-tcp-hub. AgIsoStack++ programs use it with the CANlink driver.
//
//   ISO-Bus RX -> every program + the firmware's own work switch / engage messages (ISO_Receive)
//   program TX -> ISO-Bus + the other programs. NOT the firmware: nobody can engage the steering over TCP.
//
// Only the ISO-Bus is reachable, never the V-Bus (steering valve) or the K-Bus. There is no password: whoever is on
// the network can send on the ISO-Bus.
// While the hub is on, the Teensy itself sends nothing on the ISO-Bus (no GPS). It only claims its address on a
// Fendt (Brand 3), whose engage message comes over the ISO-Bus, addressed to it.
//
// Nothing here may wait: this runs in the same loop() as the steering.

#define HUB_EE_ADDR       205        // 1 = on
#define HUB_RX_RING       512        // frames, power of two: receive interrupt -> loop()
#define HUB_LOG           2048       // frames, power of two: over 1 s of a full bus for a program that does not read
#define HUB_BUS_QUEUE_MAX 128        // frames waiting for the bus: above this the programs' data stays in TCP
#define HUB_BUS_STUCK_MS  250        // nothing sent for this long: nobody acknowledges on the bus
#define HUB_STALL_MS      10000      // a program that takes nothing for this long is disconnected
#define HUB_BATCH_MS      2          // collect frames this long into one TCP segment

bool canHubOn = false;

static EthernetServer hubServer[HUB_CLIENTS] = { EthernetServer(HUB_PORT), EthernetServer(HUB_PORT + 1), EthernetServer(HUB_PORT + 2) };
static HubClient hubClient[HUB_CLIENTS];

static CAN_message_t hubRxRing[HUB_RX_RING];         // written by the CAN2 interrupt, read by loop()
static volatile uint16_t hubRxHead = 0, hubRxTail = 0;
static volatile uint32_t hubRxDropped = 0, hubBusSent = 0;

static HubFrame hubLog[HUB_LOG];                     // every client reads it at its own pace (loop() only)
static uint32_t hubLogNext = 0;

static uint32_t hubBusRx = 0, hubBusDropped = 0, hubSentSeen = 0, hubSentMs = 0;
static bool hubBusStuck = false;

// ---------------------------------------------------------------- CAN2 interrupt
static void hubCanRx(const CAN_message_t &msg)
{
    const uint16_t next = (hubRxHead + 1) & (HUB_RX_RING - 1);
    if (next == hubRxTail) { hubRxDropped++; return; }
    hubRxRing[hubRxHead] = msg;
    hubRxHead = next;
}
static void hubCanTx(const CAN_message_t &msg) { hubBusSent++; }

// From CAN_setup(), hub on or off. The RX FIFO holds 6 frames, 3 ms of a full bus, so an interrupt empties it.
void canHubBusBegin()
{
    ISO_Bus.setFIFOFilter(ACCEPT_ALL);
    ISO_Bus.onReceive(hubCanRx);
    ISO_Bus.onTransmit(hubCanTx);
    ISO_Bus.enableFIFOInterrupt();
}

static void hubLogAdd(uint8_t from, uint32_t id, const uint8_t* data, uint8_t len)
{
    HubFrame &f = hubLog[hubLogNext % HUB_LOG];
    f.id = id;
    f.len = len > 8 ? 8 : len;
    f.from = from;
    memcpy(f.data, data, f.len);
    hubLogNext++;
}

// Next frame of the ISO-Bus, also handed to the programs. False: none.
bool canHubPop(CAN_message_t &msg)
{
    if (hubRxTail == hubRxHead) return false;
    msg = hubRxRing[hubRxTail];
    hubRxTail = (hubRxTail + 1) & (HUB_RX_RING - 1);
    hubBusRx++;
    if (canHubOn && msg.flags.extended && !msg.flags.remote) hubLogAdd(HUB_FROM_BUS, msg.id, msg.buf, msg.len);
    return true;
}

// ---------------------------------------------------------------- to the bus
static bool hubBusRoom() { return hubBusStuck || ISO_Bus.getTXQueueCount() < HUB_BUS_QUEUE_MAX; }

static void hubBusWrite(uint32_t id, const uint8_t* data, uint8_t len)
{
    // Stuck: one frame at a time, to notice when somebody is there again. The programs still hear each other.
    if (hubBusStuck && ISO_Bus.getTXQueueCount()) { hubBusDropped++; return; }
    CAN_message_t m;
    m.id = id;
    m.flags.extended = true;
    m.len = len;
    m.seq = 1;                       // keep the order (src/FlexCAN_T4/README_AOG.md)
    memcpy(m.buf, data, len);
    ISO_Bus.write(m);
}

// Nobody acknowledges (nothing connected, bus off): drop what waits, so that it is not sent late, all at once
static void hubBusCheck(uint32_t now)
{
    const uint32_t sent = hubBusSent;
    if (sent != hubSentSeen) { hubSentSeen = sent; hubSentMs = now; hubBusStuck = false; }
    const uint32_t waiting = ISO_Bus.getTXQueueCount();
    if (!waiting) hubSentMs = now;
    else if (now - hubSentMs > HUB_BUS_STUCK_MS)
    {
        hubBusDropped += waiting;
        ISO_Bus.flushTX();
        hubBusStuck = true;
        hubSentMs = now;
    }
}

// ---------------------------------------------------------------- CANlink byte commands: 43 len type data.. xor 0D
static uint8_t hubXor(const uint8_t* p, size_t n) { uint8_t x = 0; while (n--) x ^= *p++; return x; }

// The caller has checked that it fits in tx[]
static void hubPut(HubClient &c, uint8_t type, const uint8_t* a, uint8_t an, const uint8_t* b, uint8_t bn)
{
    uint8_t* p = c.tx + c.txLen;
    p[0] = 0x43;
    p[1] = 1 + an + bn;
    p[2] = type;
    if (an) memcpy(p + 3, a, an);
    if (bn) memcpy(p + 3 + an, b, bn);
    const uint8_t n = 3 + an + bn;
    p[n] = hubXor(p, n);
    p[n + 1] = 0x0D;
    c.txLen += n + 2;
}

static void hubRequestClaims()       // a new program does not know who is on the bus: everyone claims again
{
    static const uint8_t pgn[3] = { 0x00, 0xEE, 0x00 };
    hubLogAdd(HUB_FROM_HUB, 0x18EAFFFE, pgn, 3);
    hubBusWrite(0x18EAFFFE, pgn, 3);
}

static void hubCommand(uint8_t n, const uint8_t* p)      // p: a whole, checked command
{
    HubClient &c = hubClient[n];
    const uint8_t type = p[2], dataLen = p[1] - 1;
    const uint8_t* d = p + 3;
    static const uint8_t kbit250 = 0x04;
    if (type == 0x02 && dataLen >= 4 && dataLen <= 12)                    // CAN frame, 29 bit
    {
        const uint32_t id = ((uint32_t)d[0] << 24) | ((uint32_t)d[1] << 16) | ((uint32_t)d[2] << 8) | d[3];
        if (id > 0x1FFFFFFF) return;
        c.in++;
        hubLogAdd(n, id, d + 4, dataLen - 4);
        hubBusWrite(id, d + 4, dataLen - 4);
    }
    else if (type == 0x56 && dataLen == 0) hubPut(c, 0x56, &kbit250, 1, nullptr, 0);      // which bit rate?
    else if (type == 0x57 && dataLen == 1)                                // set the bit rate: the ISO-Bus is 250 kbit/s
    {
        if (d[0] == kbit250) hubPut(c, 0x57, &kbit250, 1, nullptr, 0);
        else                 hubPut(c, 0x48, nullptr, 0, nullptr, 0);     // busy
    }
    else if (type == 0xA5 && dataLen == 4 && d[0] == 0x00)                // object dictionary read
    {
        const uint8_t head[4] = { 0x40, d[1], d[2], d[3] };
        char id[18] = "";
        if (d[1] == 0x07 && d[2] == 0x30 && d[3] == 0x02)                 // 0x3007:02 device ID
            snprintf(id, sizeof(id), "%02X:%02X:%02X:%02X:%02X:%02X", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
        hubPut(c, 0xA5, head, 4, (const uint8_t*)id, strlen(id));
    }
}

static void hubRead(uint8_t n)
{
    HubClient &c = hubClient[n];
    const int waiting = c.sock.available();
    const int room = sizeof(c.rx) - c.rxLen;
    if (waiting > 0 && room > 0)
    {
        const int r = c.sock.read(c.rx + c.rxLen, waiting < room ? waiting : room);
        if (r > 0) c.rxLen += r;
    }
    uint16_t at = 0;
    while (c.rxLen - at >= 2)
    {
        const uint8_t* p = c.rx + at;
        const uint16_t size = p[1] + 4;
        if (p[0] != 0x43 || p[1] == 0) { at++; continue; }
        if (c.rxLen - at < size) break;                                   // the rest is still to come
        if (p[size - 1] != 0x0D || hubXor(p, size - 2) != p[size - 2]) { at++; continue; }
        if (!hubBusRoom() || c.txLen + 32 > (int)sizeof(c.tx)) break;          // later
        hubCommand(n, p);
        at += size;
    }
    if (at) { c.rxLen -= at; memmove(c.rx, c.rx + at, c.rxLen); }
}

static void hubClose(uint8_t n, const char* why)
{
    HubClient &c = hubClient[n];
    if (!c.on) return;
    c.on = false;
    c.sock.stop();
    webLog("[hub] port %u disconnected (%s): %lu frames in, %lu out, %lu lost", HUB_PORT + n, why, c.in, c.out, c.lost);
}

static void hubSend(uint8_t n, uint32_t now)
{
    HubClient &c = hubClient[n];
    if (hubLogNext - c.next > HUB_LOG)                                    // it fell behind: skip to newer frames
    {
        const uint32_t to = hubLogNext - HUB_LOG / 2;
        c.lost += to - c.next;
        c.next = to;
    }
    if (c.txSent == c.txLen) c.txSent = c.txLen = 0;
    while (c.txSent == 0 && c.next != hubLogNext && c.txLen + 17 + 32 <= (int)sizeof(c.tx))   // 32: room for an answer
    {
        const HubFrame &f = hubLog[c.next++ % HUB_LOG];
        if (f.from == n) continue;                                        // its own
        const uint8_t id[4] = { (uint8_t)(f.id >> 24), (uint8_t)(f.id >> 16), (uint8_t)(f.id >> 8), (uint8_t)f.id };
        hubPut(c, 0x02, id, 4, f.data, f.len);
        c.out++;
    }
    const int left = c.txLen - c.txSent;
    if (!left || (now - c.lastSendMs < HUB_BATCH_MS && left < 700)) return;
    int room = c.sock.availableForWrite();                                // never more: write() would wait for room
    if (room > left) room = left;
    const size_t w = room > 0 ? c.sock.write(c.tx + c.txSent, room) : 0;
    if (w)
    {
        c.txSent += w;
        c.lastSendMs = now;
        c.stallMs = 0;
    }
    else if (!c.stallMs) c.stallMs = now | 1;
    else if ((int32_t)(now - c.stallMs) > HUB_STALL_MS) hubClose(n, "it does not read");
}

static void hubAccept(uint8_t n, uint32_t now)
{
    HubClient &c = hubClient[n];
    EthernetClient s = hubServer[n].accept();
    if (!s) return;
    if (c.on) { c.replaced++; hubClose(n, "replaced by a new connection, two programs on this port?"); }
    c.sock = s;
    c.on = true;
    c.sinceMs = now;
    c.lastSendMs = c.stallMs = 0;
    c.claimReqs = 0;
    c.next = hubLogNext;
    c.in = c.out = c.lost = 0;
    c.rxLen = c.txLen = c.txSent = 0;
    webLog("[hub] port %u connected", HUB_PORT + n);
}

// ---------------------------------------------------------------- setup and loop
void canHubLoad() { canHubOn = EEPROM.read(HUB_EE_ADDR) == 1; }           // before Ethernet.begin()
void canHubSave(bool on) { EEPROM.update(HUB_EE_ADDR, on ? 1 : 0); }      // the caller restarts the Teensy

void canHubSetup()                   // from setup(), after Ethernet.begin()
{
    if (!canHubOn) return;
    for (uint8_t n = 0; n < HUB_CLIENTS; n++) hubServer[n].begin();
    webLog("[hub] ISO-Bus over TCP (CANlink protocol) on ports %u - %u", HUB_PORT, HUB_PORT + HUB_CLIENTS - 1);
}

void canHubLoop()                    // from loop(), after ISO_Receive()
{
    if (!canHubOn) return;
    const uint32_t now = millis();
    static uint32_t acceptMs = 0;
    const bool accept = now - acceptMs >= 20;
    if (accept) acceptMs = now;
    hubBusCheck(now);
    for (uint8_t n = 0; n < HUB_CLIENTS; n++)
    {
        HubClient &c = hubClient[n];
        if (accept) hubAccept(n, now);
        if (!c.on) continue;
        static const uint16_t claimAt[3] = { 0, 1000, 3000 };             // again later: it may not listen yet
        if (c.claimReqs < 3 && now - c.sinceMs >= claimAt[c.claimReqs]) { c.claimReqs++; hubRequestClaims(); }
        hubRead(n);
        if (accept && !c.sock.connected()) { hubClose(n, "closed by the program"); continue; }
        hubSend(n, now);
    }
}

void canHubService()                 // from the serial service tool's loop, which stops loop()
{
    if (!canHubOn) return;
    CAN_message_t msg;
    while (canHubPop(msg)) {}
    canHubLoop();
}

void canHubJson(Json &j)             // GET /api/status
{
    j.obj("hub");
    j.bo("on", canHubOn);
    j.u("busRx", hubBusRx);
    j.u("busTx", hubBusSent);
    j.u("rxLost", hubRxDropped + ISO_Bus.getFifoOverflows());
    j.u("txLost", hubBusDropped);
    j.bo("stuck", hubBusStuck);
    j.arr("clients");
    for (uint8_t n = 0; n < HUB_CLIENTS; n++)
    {
        const HubClient &c = hubClient[n];
        j.open();
        j.u("port", HUB_PORT + n);
        j.bo("on", c.on);
        j.u("in", c.in);
        j.u("out", c.out);
        j.u("lost", c.lost);
        j.u("replaced", c.replaced);
        j.close();
    }
    j.closeArr();
    j.close();
}
