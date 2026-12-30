/* zSteerMon.ino - steering bus monitor for the Status page (CaseIH / New Holland, brand 2).
   AOG_CAN_Teensy4.1, 2026. Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// For wheels that do not come to rest at a fixed target. Only listens, nothing is sent.
//  - Another sender of our steering command 0CAD08AA, for example the factory controller. The CAN controller does not
//    receive its own frames (SRX_DIS), so every 0CAD08AA received here comes from somebody else.
//  - How much the measured curve (from the valve) and the curve we ask for moved.
//  - How even our own sending is (40 ms).
// All values are of the last complete window of MON_WINDOW_MS.

#define MON_CMD_ID     0x0CAD08AA
#define MON_WINDOW_MS  2000

struct SteerMon
{
    uint16_t other, otherOn;         // frames of another sender, and how many of them ask to steer
    uint16_t own, ownGapMax;         // our frames, longest time between two of them (ms)
    uint16_t estMin, estMax, estN, setMin, setMax;
    uint16_t valveChanges;           // changes of the valve state
};
static const SteerMon monEmpty = { 0, 0, 0, 0, 0xFFFF, 0, 0, 0xFFFF, 0, 0 };
static SteerMon monNow = monEmpty, monLast = monEmpty;
static uint32_t monStartMs = 0, monOwnMs = 0;
static uint16_t monOtherCurve = 0;
static int16_t monValve = -1;
static bool monOtherOn = false;

void steerMonRx(const CAN_message_t &msg)      // every frame from the V_Bus
{
    if (Brand != 2 || !msg.flags.extended || msg.len < 3) return;
    const uint16_t curve = msg.buf[0] | (msg.buf[1] << 8);
    if (msg.id == MON_CMD_ID)
    {
        monNow.other++;
        if ((msg.buf[2] & 3) == 1) monNow.otherOn++;
        monOtherCurve = curve;
    }
    else if (msg.id == 0x0CACAA08)
    {
        monNow.estN++;
        if (curve < monNow.estMin) monNow.estMin = curve;
        if (curve > monNow.estMax) monNow.estMax = curve;
        if (monValve >= 0 && monValve != msg.buf[2]) monNow.valveChanges++;
        monValve = msg.buf[2];
    }
}

void steerMonSent()                            // after every VBus_Send()
{
    if (Brand != 2) return;
    const uint32_t now = millis();
    if (monOwnMs && now - monOwnMs > monNow.ownGapMax) monNow.ownGapMax = min(now - monOwnMs, (uint32_t)65535);
    monOwnMs = now;
    monNow.own++;
    if (setCurve < monNow.setMin) monNow.setMin = setCurve;
    if (setCurve > monNow.setMax) monNow.setMax = setCurve;
}

void steerMonLoop()
{
    if (Brand != 2 || millis() - monStartMs < MON_WINDOW_MS) return;
    monStartMs = millis();
    monLast = monNow;
    monNow = monEmpty;
    const bool other = monLast.other > 0;
    if (other != monOtherOn)
    {
        monOtherOn = other;
        if (other) webLog("[steer] another controller sends the steering command 0CAD08AA: %u in %u ms, %u of them ask to steer, curve %u",
                          monLast.other, MON_WINDOW_MS, monLast.otherOn, monOtherCurve);
        else webLog("[steer] the other sender of 0CAD08AA has stopped");
    }
}

void steerMonJson(Json &j)                     // GET /api/status
{
    j.obj("mon");
    j.bo("on", Brand == 2);
    j.num("other", monLast.other * 1000.0 / MON_WINDOW_MS, 1);
    j.num("otherOn", monLast.otherOn * 1000.0 / MON_WINDOW_MS, 1);
    j.u("otherCurve", monOtherCurve);
    j.num("own", monLast.own * 1000.0 / MON_WINDOW_MS, 1);
    j.u("gap", monLast.ownGapMax);
    j.i("est", monLast.estN ? monLast.estMax - monLast.estMin : -1);
    j.i("set", monLast.own ? monLast.setMax - monLast.setMin : -1);
    j.u("valve", monLast.valveChanges);
    j.close();
}
