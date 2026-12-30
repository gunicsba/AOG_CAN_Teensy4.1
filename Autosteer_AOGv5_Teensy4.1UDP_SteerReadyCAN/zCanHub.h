/* zCanHub.h - types of the ISO-Bus TCP hub (zCanHub.ino). In a header because the Arduino IDE puts the function
   prototypes it generates before any type defined in an .ino file.
   AOG_CAN_Teensy4.1, 2026. Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
#ifndef ZCANHUB_H
#define ZCANHUB_H

#include <NativeEthernet.h>
#include "zWebJson.h"

#define HUB_CLIENTS   3              // one program per port
#define HUB_PORT      30000          // ... 30002
#define HUB_FROM_BUS  0xFE           // HubFrame.from: 0 .. HUB_CLIENTS-1 = that client
#define HUB_FROM_HUB  0xFF

struct HubFrame
{
    uint32_t id;                     // 29 bit
    uint8_t  len, from;
    uint8_t  data[8];
};

struct HubClient
{
    EthernetClient sock;
    bool     on;
    uint32_t sinceMs, lastSendMs, stallMs;   // stallMs: since when the socket takes nothing (0 = it does)
    uint8_t  claimReqs;                      // Requests for Address Claim sent since it connected
    uint32_t next;                           // its next frame in the log
    uint32_t in, out, lost;
    uint32_t replaced;                       // connections that pushed out the one before, since start-up
    uint16_t rxLen, txLen, txSent;
    uint8_t  rx[1024], tx[1460];
};

extern bool canHubOn;

#endif
