// New Holland 2026 gateway (Brand 10)
//
// The Teensy is cut into the steering CAN between the tractor and the steering valve block:
//
//   Tractor ── V_Bus (CAN3) ──[ Teensy ]── ISO_Bus (CAN2) ── Steering valve block
//
// Step 1 (this): transparent bridge. Every frame received on one side is sent unchanged on the other,
// both ways, standard and extended IDs, no address claim of our own on either side.
// Next steps: read the valve state / wheel angle from the valve side for AgOpenGPS, then take over
// intendToSteer (and the curvature) in the tractor's steering command while AgOpenGPS steers.
//
// The forwarding runs in the CAN receive interrupts (FlexCAN_T4 calls onReceive from the interrupt as
// long as events() is never called), so it keeps going while the main loop is busy, also while the
// serial service tool is open. It stops while the Teensy boots, restarts or flashes a new firmware.
// The valve side segment needs its own 120 ohm termination at the Teensy end.
//
// Order: frames are written with seq = 1 (one TX mailbox, the rest waits in the library's TX queue), so
// they leave in the order they came in. This needs the patched FlexCAN_T4 in src/FlexCAN_T4 (AgIsoStack++
// fix #987): the Teensyduino copy lets a sequential write() jump ahead of queued frames and can lose one.
// The CAN interrupts get a higher priority than USB, serial and the rest, so a busy USB serial (CAN dump)
// cannot hold them up: the RX FIFO is only 6 frames deep.
//
// Old frames are never sent: a frame that waited more than NH_TX_MAX_AGE_MS in the TX queue is dropped
// (setTxMaxAge, an addition to the patched FlexCAN_T4), and when a bus has not sent anything for that long
// while frames wait (no ACK, bus off, cable off), its queue and mailbox are emptied (flushTX), so nothing
// old reaches the valve or the tractor when the bus comes back.
//
// 'T' shows the forwarding delay (receive interrupt -> frame sent on the other bus) and the longest gap of
// a few periodic messages, to see if we lose frames or are too slow.
// Wiring test: 'C' = CAN dump, 'T' = statistics, 'B<kbps>' = CAN2 bit rate (zCanDump.ino).

#define NH_CAN_IRQ_PRIORITY 16       //lower = more urgent; systick / PendSV 32, USB 112, default 128. Both CAN ports the same, they must not interrupt each other

#define NH_TX_MAX_AGE_MS 100         //a frame older than this is not sent any more

#define NH_TO_VALVE   0              //sent on ISO_Bus (CAN2)
#define NH_TO_TRACTOR 1              //sent on V_Bus (CAN3)

//Per direction, used from the CAN interrupts only (same priority, they do not interrupt each other)
struct NhStat
{
    uint32_t rx, queued;             //queued = the TX mailbox was busy, the frame waited behind others (normal)
    uint32_t latCount, latSum, latMax, over1ms, over5ms;   //only NH_TO_VALVE: delay of 0CFF4213, see below
};
NhStat nhStat[2], nhStatCopy[2];

//Stalled bus check per direction (CAN interrupts only)
bool nhPending[2];                   //a frame is waiting or being sent
uint32_t nhPendingSinceMs[2];        //since when the frame now in the mailbox waits
uint32_t nhFlushes[2];               //queue emptied because the bus did not send for NH_TX_MAX_AGE_MS

//Before every write: if this direction's bus has not sent anything for NH_TX_MAX_AGE_MS although frames
//wait, empty its queue and mailbox
static void nhStallCheck(uint8_t dir, uint32_t ms)
{
    if (nhPending[dir] && ms - nhPendingSinceMs[dir] > NH_TX_MAX_AGE_MS)
    {
        if (dir == NH_TO_VALVE) ISO_Bus.flushTX(); else V_Bus.flushTX();
        nhPending[dir] = false;
        nhFlushes[dir]++;
    }
    if (!nhPending[dir]) { nhPending[dir] = true; nhPendingSinceMs[dir] = ms; }
}

//TX complete of this direction's bus. The library loads the next queued frame after this callback, so a
//non-empty queue means the next frame starts now.
static void nhSentOk(uint8_t dir)
{
    uint32_t queued = (dir == NH_TO_VALVE) ? ISO_Bus.getTXQueueCount() : V_Bus.getTXQueueCount();
    nhPending[dir] = queued > 0;
    nhPendingSinceMs[dir] = millis();
}

//Longest gap between two frames of a periodic message, as received by the Teensy. Much more than the period
//means a frame was lost (RX FIFO overflow) or the sender was late.
struct NhGap
{
    uint32_t id;
    uint16_t periodMs;
    uint32_t lastUs, maxUs, count;
};
NhGap nhGaps[] = {
    { 0x0CFF4213, 20, 0, 0, 0 },     //0x13 safety CRC, 50 Hz, tractor side
    { 0x0CAD08AA, 50, 0, 0, 0 },     //0xAA guidance command to the valve, 20 Hz, tractor side
    { 0x0CACAA08, 36, 0, 0, 0 },     //valve AC00 to 0xAA, ~28 Hz, valve side
    { 0x0CAC1308, 36, 0, 0, 0 },     //valve AC00 to 0x13, ~28 Hz, valve side
};
#define NH_GAPS (sizeof(nhGaps) / sizeof(nhGaps[0]))

static void nhGapCheck(const CAN_message_t &msg, uint32_t now)
{
    if (!msg.flags.extended) return;
    for (uint8_t i = 0; i < NH_GAPS; i++)
    {
        if (msg.id != nhGaps[i].id) continue;
        if (nhGaps[i].count && now - nhGaps[i].lastUs > nhGaps[i].maxUs) nhGaps[i].maxUs = now - nhGaps[i].lastUs;
        nhGaps[i].lastUs = now;
        nhGaps[i].count++;
        return;
    }
}

//0x13 safety message 0CFF4213 (50 Hz): its rolling counter is the low nibble of byte 5. A skip means a lost
//frame. Checked where the Teensy receives it (tractor side) and where it has left on the valve side (TX
//complete), so we can tell if a frame is lost on the way in (RX FIFO full / not sent by the tractor) or out.
#define NH_SAFETY_ID 0x0CFF4213
struct NhCounter
{
    int8_t last;                     //-1 = none yet
    uint32_t frames, skips, lost;    //lost = frames missing (a skip of 2 = 1 lost)
};
NhCounter nhSafetyRx = { -1, 0, 0, 0 }, nhSafetyTx = { -1, 0, 0, 0 };
uint32_t nhSafetyRxUs[16];           //receive time of 0CFF4213 by its counter, for its forwarding delay

static void nhSafetyDelay(const CAN_message_t &msg)
{
    uint32_t d = micros() - nhSafetyRxUs[msg.buf[5] & 0x0F];
    NhStat &st = nhStat[NH_TO_VALVE];
    st.latCount++;
    st.latSum += d;
    if (d > st.latMax) st.latMax = d;
    if (d > 1000) st.over1ms++;
    if (d > 5000) st.over5ms++;
}

static void nhCounterCheck(uint8_t which, const CAN_message_t &msg)
{
    if (!msg.flags.extended || msg.id != NH_SAFETY_ID || msg.len < 6) return;
    NhCounter &c = which ? nhSafetyTx : nhSafetyRx;
    int8_t now = msg.buf[5] & 0x0F;
    if (c.last >= 0 && now != ((c.last + 1) & 0x0F))
    {
        c.skips++;
        c.lost += (now - c.last - 1) & 0x0F;
    }
    c.last = now;
    c.frames++;
    if (which == 0) nhSafetyRxUs[now] = micros();
    else nhSafetyDelay(msg);
}

//Missed TX complete: the library's write() puts a frame straight into the free mailbox and clears the
//mailbox's flag first. If the previous frame of that mailbox had just been sent and its TX complete interrupt
//had not run yet (we are in the other bus's interrupt, same priority), its onTransmit never comes: the frame
//was sent, only the notice is lost. Seen before a write, from the registers, and counted as sent here.
uint8_t nhTxMb[2];                   //the library's sequential TX mailbox (first TX mailbox) per direction
uint32_t nhTxBase[2] = { 0x401D4000UL, 0x401D8000UL };   //CAN2 (to the valve), CAN3 (to the tractor)
uint32_t nhMissedTxIrq[2];

static void nhSent(uint8_t dir, const CAN_message_t &msg);

static void nhBeforeWrite(uint8_t dir)
{
    uint32_t b = nhTxBase[dir];
    uint8_t mb = nhTxMb[dir];
    if (!(FLEXCANb_IFLAG1(b) & (1UL << mb))) return;                                  //no TX complete waiting
    uint32_t cs = FLEXCANb_MBn_CS(b, mb);
    if (FLEXCAN_get_code(cs) != FLEXCAN_MB_CODE_TX_INACTIVE) return;
    uint32_t queued = (dir == NH_TO_VALVE) ? ISO_Bus.getTXQueueCount() : V_Bus.getTXQueueCount();
    if (queued) return;                                                                //write() will queue, the interrupt still comes
    CAN_message_t m;                                                                   //the frame just sent, from the mailbox
    m.flags.extended = (cs >> 21) & 1;
    m.id = FLEXCANb_MBn_ID(b, mb) & 0x1FFFFFFF;
    if (!m.flags.extended) m.id >>= 18;
    m.len = (cs >> 16) & 0xF;
    uint32_t w0 = FLEXCANb_MBn_WORD0(b, mb), w1 = FLEXCANb_MBn_WORD1(b, mb);
    for (uint8_t i = 0; i < 4; i++) { m.buf[i] = w0 >> (24 - 8 * i); m.buf[4 + i] = w1 >> (24 - 8 * i); }
    m.mb = mb;
    nhMissedTxIrq[dir]++;
    nhSent(dir, m);
}

//V_Bus receive interrupt: tractor -> valve block
void nhFromTractor(const CAN_message_t &msg)
{
    uint32_t now = micros();
    CAN_message_t out = msg;
    out.seq = 1;                             //keep the order (see the top)
    nhStallCheck(NH_TO_VALVE, millis());
    nhBeforeWrite(NH_TO_VALVE);
    if (ISO_Bus.write(out) != 1) nhStat[NH_TO_VALVE].queued++;
    nhStat[NH_TO_VALVE].rx++;
    nhGapCheck(msg, now);
    nhCounterCheck(0, msg);
    canDumpPush(3, msg);
}

//ISO_Bus receive interrupt: valve block -> tractor
void nhFromValve(const CAN_message_t &msg)
{
    uint32_t now = micros();
    CAN_message_t out = msg;
    out.seq = 1;
    nhStallCheck(NH_TO_TRACTOR, millis());
    nhBeforeWrite(NH_TO_TRACTOR);
    if (V_Bus.write(out) != 1) nhStat[NH_TO_TRACTOR].queued++;
    nhStat[NH_TO_TRACTOR].rx++;
    nhGapCheck(msg, now);
    canDumpPush(2, msg);
}

//TX complete interrupts: the forwarded frame is on the other bus now
static void nhSent(uint8_t dir, const CAN_message_t &msg)
{
    nhSentOk(dir);
    if (dir == NH_TO_VALVE) nhCounterCheck(1, msg);
}
void nhSentToValve(const CAN_message_t &msg)   { nhSent(NH_TO_VALVE, msg); }
void nhSentToTractor(const CAN_message_t &msg) { nhSent(NH_TO_TRACTOR, msg); }

//First TX mailbox of a FlexCAN port (after the FIFO area) = the one the library uses for seq frames
static uint8_t nhFirstTxMb(uint32_t base)
{
    for (uint8_t i = 8; i < 64; i++) if (FLEXCAN_get_code(FLEXCANb_MBn_CS(base, i)) >> 3) return i;
    return 8;
}

//Called from CAN_setup() instead of the brand setup when Brand == 10
void nhGatewaySetup()
{
    V_Bus.begin();
    V_Bus.setBaudRate(250000);
    V_Bus.enableFIFO();
    V_Bus.setFIFOFilter(ACCEPT_ALL);

    ISO_Bus.begin();
    ISO_Bus.setBaudRate(250000);
    ISO_Bus.enableFIFO();
    ISO_Bus.setFIFOFilter(ACCEPT_ALL);

    V_Bus.onReceive(nhFromTractor);
    ISO_Bus.onReceive(nhFromValve);
    ISO_Bus.onTransmit(nhSentToValve);
    V_Bus.onTransmit(nhSentToTractor);
    nhTxMb[NH_TO_VALVE] = nhFirstTxMb(nhTxBase[NH_TO_VALVE]);
    nhTxMb[NH_TO_TRACTOR] = nhFirstTxMb(nhTxBase[NH_TO_TRACTOR]);
    ISO_Bus.setTxMaxAge(NH_TX_MAX_AGE_MS);
    V_Bus.setTxMaxAge(NH_TX_MAX_AGE_MS);
    NVIC_SET_PRIORITY(IRQ_CAN2, NH_CAN_IRQ_PRIORITY);
    NVIC_SET_PRIORITY(IRQ_CAN3, NH_CAN_IRQ_PRIORITY);
    V_Bus.enableFIFOInterrupt();
    ISO_Bus.enableFIFOInterrupt();

    //K_Bus is not used by the gateway yet, keep it quiet
    K_Bus.begin();
    K_Bus.setBaudRate(250000);
    K_Bus.enableFIFO();
    K_Bus.setFIFOFilter(REJECT_ALL);

    Serial.println("New Holland 2026 gateway running: V_Bus (CAN3) = tractor <-> ISO_Bus (CAN2) = valve block, all frames both ways");
    Serial.println("C = CAN dump, T = CAN statistics");
}

static void nhPrintDir(const char* name, uint8_t dir)
{
    const NhStat &t = nhStatCopy[dir];
    Serial.print(name); Serial.print(t.rx); Serial.print(" frames since the last T ("); Serial.print(t.queued);
    Serial.println(" waited for the TX mailbox, normal)");
    Serial.print("#     since start: dropped as too old (> "); Serial.print(NH_TX_MAX_AGE_MS); Serial.print(" ms) ");
    Serial.print(dir == NH_TO_VALVE ? ISO_Bus.getTxDropped() : V_Bus.getTxDropped());
    Serial.print(", queue emptied because the bus did not send "); Serial.print(nhFlushes[dir]);
    Serial.print(", TX complete notices lost (counted as sent) "); Serial.println(nhMissedTxIrq[dir]);
    if (dir != NH_TO_VALVE) return;
    Serial.print("#     0CFF4213 delay (received -> sent to the valve) since the last T: ");
    if (!t.latCount) { Serial.println("no frames"); return; }
    Serial.print("avg "); Serial.print(t.latSum / t.latCount);
    Serial.print(" us, max "); Serial.print(t.latMax);
    Serial.print(" us, > 1 ms: "); Serial.print(t.over1ms);
    Serial.print(", > 5 ms: "); Serial.print(t.over5ms);
    Serial.print(" of "); Serial.println(t.latCount);
}

void nhGatewayPrintStats()
{
    //Copy with the interrupts off, then reset the "since the last T" values
    NhGap g[NH_GAPS];
    noInterrupts();
    for (uint8_t d = 0; d < 2; d++)
    {
        nhStatCopy[d] = nhStat[d];
        nhStat[d] = NhStat();        //every T shows the time since the previous T
    }
    memcpy(g, nhGaps, sizeof(g));
    for (uint8_t i = 0; i < NH_GAPS; i++) nhGaps[i].maxUs = 0;
    NhCounter crx = nhSafetyRx, ctx = nhSafetyTx;
    interrupts();

    Serial.print("#  RX FIFO (6 frames) since start: V_Bus/tractor almost full "); Serial.print(V_Bus.getFifoWarnings());
    Serial.print(", OVERFLOW (frame lost) "); Serial.print(V_Bus.getFifoOverflows());
    Serial.print(" | ISO_Bus/valve almost full "); Serial.print(ISO_Bus.getFifoWarnings());
    Serial.print(", OVERFLOW "); Serial.println(ISO_Bus.getFifoOverflows());
    nhPrintDir("#  Gateway tractor -> valve: ", NH_TO_VALVE);
    nhPrintDir("#  Gateway valve -> tractor: ", NH_TO_TRACTOR);
    Serial.print("#  0CFF4213 (0x13 safety, 50 Hz) since start: received from the tractor ");
    Serial.print(crx.frames); Serial.print(", lost before the Teensy "); Serial.print(crx.lost);
    Serial.print(" | sent to the valve "); Serial.print(ctx.frames); Serial.print(", lost "); Serial.println(ctx.lost);
    Serial.println("#     (lost on the way out = lost minus lost before the Teensy)");
    for (uint8_t i = 0; i < NH_GAPS; i++)
    {
        Serial.print("#   longest gap since the last T "); Serial.print(g[i].id, HEX);
        Serial.print(" (every "); Serial.print(g[i].periodMs); Serial.print(" ms): ");
        if (!g[i].count) { Serial.println("not seen"); continue; }
        Serial.print(g[i].maxUs / 1000.0f, 1); Serial.println(" ms");
    }
}
