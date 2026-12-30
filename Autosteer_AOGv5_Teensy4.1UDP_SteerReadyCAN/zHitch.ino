/* zHitch.ino - work switch from the tractor's rear hitch.
   AOG_CAN_Teensy4.1, 2026. Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// ISO 11783-7 "Primary or rear hitch status", PGN 65093 (0xFE45), usually every 100 ms:
//   byte 1          position, 0.4 %/bit, 0 = down, 250 = up, above 250 = error / not available
//   byte 2 bits 8-7 in-work indication: 00 out of work, 01 in work, 10 error, 11 not available
// On the ISO-Bus of any brand and, on CaseIH / New Holland, on the K-Bus. There the K-Bus is used while it is heard.
//
// Threshold mode (default): AgOpenGPS "pressure sensor" on, in work below its value (0-250 x 0.4 %).
// In-work mode (web page, EEPROM 206): the tractor's own in-work bits, without the pressure sensor setting. If the
// tractor does not send them, the threshold is used.
// No message for HITCH_TIMEOUT_MS: not in work.

#define HITCH_EE_ADDR     206        // 1 = in-work mode
#define HITCH_TIMEOUT_MS  2000

bool hitchInWorkMode = false;
bool hitchWork = false;              // the hitch says: in work
static uint8_t hitchPos = 0xFF, hitchBits = 3, hitchBus = 0;   // hitchBus: 1 = K-Bus, 2 = ISO-Bus, 0 = nothing heard
static uint32_t hitchMs = 0;

bool hitchIsFrame(const CAN_message_t &msg) { return msg.flags.extended && ((msg.id >> 8) & 0x3FFFF) == 0xFE45; }

void hitchReceive(uint8_t bus, const CAN_message_t &msg)
{
    if (Brand == 7 || msg.len < 2) return;
    if (bus == 2 && hitchBus == 1) return;                      // the K-Bus is heard
    hitchBus = bus;
    hitchMs = millis();
    hitchPos = msg.buf[0];
    hitchBits = msg.buf[1] >> 6;
    pressureReading = hitchPos;
}

void hitchLoop()                     // from the timed loop, before the work switch is used
{
    if (hitchBus && millis() - hitchMs > HITCH_TIMEOUT_MS)
    {
        hitchBus = 0;
        hitchPos = 0xFF;
        hitchBits = 3;
    }
    if (hitchInWorkMode && hitchBits < 2) hitchWork = hitchBits == 1;
    else hitchWork = steerConfig.PressureSensor == 1 && hitchPos <= 250 && hitchPos < steerConfig.PulseCountMax;
}

void hitchLoad() { hitchInWorkMode = EEPROM.read(HITCH_EE_ADDR) == 1; }
void hitchSave(bool inWork) { hitchInWorkMode = inWork; EEPROM.update(HITCH_EE_ADDR, inWork ? 1 : 0); }

void hitchJson(Json &j)              // GET /api/status
{
    j.obj("hitch");
    j.i("bus", hitchBus);
    j.num("pos", hitchPos <= 250 ? hitchPos * 0.4 : NAN, 1);
    j.i("bits", hitchBits);
    j.bo("work", hitchWork);
    j.close();
}
