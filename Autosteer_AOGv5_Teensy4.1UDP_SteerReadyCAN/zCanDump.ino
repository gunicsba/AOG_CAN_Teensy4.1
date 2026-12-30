// CAN dump on the serial monitor, for checking the wiring and logging traffic
//
// 'C' (main loop or service tool) toggles it, 'T' prints the CAN statistics.
// Lines are in the Linux candump log format, so a saved serial log can be replayed with can-utils
// or opened in SavvyCAN:
//   (seconds.micros) canN ID#DATA       e.g. (12.345678) can3 0CACAA08#1027FDFFFFFFFFFF
//   can1 = K_Bus, can2 = ISO_Bus, can3 = V_Bus (the Teensy CAN1/CAN2/CAN3 ports)
//
// Normal brands: only the frames that pass the brand's filters are shown, printed from the main loop.
// New Holland 2026 gateway (Brand 10): every frame of both buses, captured in the receive interrupt
// into the ring below, so the dump also runs while the service tool is open.

struct CanDumpEntry
{
    CAN_message_t msg;
    uint32_t us;
    uint8_t bus;
};

#define CANDUMP_RING 512                                  //power of two
CanDumpEntry canDumpRing[CANDUMP_RING];
volatile uint16_t canDumpHead = 0;                        //written by the CAN interrupts only
volatile uint16_t canDumpTail = 0;                        //written by the main loop only
volatile uint32_t canDumpDropped = 0;                     //ring was full (serial too slow)

//From the CAN receive interrupts (gateway). CAN2 and CAN3 have the same interrupt priority, they do not
//interrupt each other, so the ring has one writer at a time.
void canDumpPush(uint8_t bus, const CAN_message_t &msg)
{
    if (!canDumpOn) return;
    uint16_t next = (canDumpHead + 1) & (CANDUMP_RING - 1);
    if (next == canDumpTail) { canDumpDropped++; return; }
    canDumpRing[canDumpHead].msg = msg;
    canDumpRing[canDumpHead].us = micros();
    canDumpRing[canDumpHead].bus = bus;
    canDumpHead = next;
}

void canDumpPrint(uint8_t bus, const CAN_message_t &msg, uint32_t us)
{
    char line[64];
    int n = snprintf(line, sizeof(line), "(%lu.%06lu) can%u ", us / 1000000UL, us % 1000000UL, bus);
    if (msg.flags.extended) n += snprintf(line + n, sizeof(line) - n, "%08lX#", msg.id);
    else n += snprintf(line + n, sizeof(line) - n, "%03lX#", msg.id);
    if (msg.flags.remote) n += snprintf(line + n, sizeof(line) - n, "R");
    else for (uint8_t i = 0; i < msg.len && i < 8; i++) n += snprintf(line + n, sizeof(line) - n, "%02X", msg.buf[i]);
    Serial.println(line);
}

//From the main loop and the service tool loop: print what the interrupts captured
void canDumpPoll()
{
    if (!canDumpOn) return;
    for (uint8_t i = 0; i < 32 && canDumpTail != canDumpHead; i++)
    {
        CanDumpEntry &e = canDumpRing[canDumpTail];
        canDumpPrint(e.bus, e.msg, e.us);
        canDumpTail = (canDumpTail + 1) & (CANDUMP_RING - 1);
    }
}

void canDumpToggle()
{
    if (!canDumpOn)
    {
        canDumpTail = canDumpHead;                        //start clean
        canDumpDropped = 0;
        canDumpOn = true;
        Serial.println("# CAN dump ON (C = off, T = statistics). can1 = K_Bus, can2 = ISO_Bus, can3 = V_Bus");
        if (Brand == 10) Serial.println("# New Holland 2026 gateway: can3 = tractor side, can2 = valve block side");
        else Serial.println("# Only frames passing this brand's CAN filters are shown");
    }
    else
    {
        canDumpOn = false;
        Serial.print("# CAN dump OFF, frames dropped (serial too slow): ");
        Serial.println(canDumpDropped);
    }
}

//Wiring test: change the CAN2 (ISO_Bus) bit rate until the next restart. When the rate is right, the RX error
//counter goes down with every good frame and the port gets back to error active (watch with T, or C).
void canSetIsoBaud(uint32_t kbps)
{
    if (kbps != 125 && kbps != 250 && kbps != 500 && kbps != 1000)
    {
        Serial.println("# B125, B250, B500 or B1000 (kbit/s), CAN2 = ISO_Bus, until restart");
        return;
    }
    ISO_Bus.setBaudRate(kbps * 1000UL);
    Serial.print("# CAN2 (ISO_Bus) now "); Serial.print(kbps); Serial.println(" kbit/s until restart. T = statistics, C = dump");
}

//Error state of one FlexCAN port from its registers (base address of CAN1/2/3)
static void canPrintBusState(const char* name, uint32_t base)
{
    uint32_t ecr = FLEXCANb_ECR(base);
    uint32_t flt = (FLEXCANb_ESR1(base) >> 4) & 0x3;
    Serial.print(name);
    Serial.print(flt == 0 ? "error active (OK)" : flt == 1 ? "ERROR PASSIVE" : "BUS OFF");
    Serial.print(", TX errors "); Serial.print(ecr & 0xFF);
    Serial.print(", RX errors "); Serial.println((ecr >> 8) & 0xFF);
}

void canPrintStats()
{
    Serial.println("# CAN statistics");
    canPrintBusState("#  can1 K_Bus:   ", 0x401D0000UL);
    canPrintBusState("#  can2 ISO_Bus: ", 0x401D4000UL);
    canPrintBusState("#  can3 V_Bus:   ", 0x401D8000UL);
    if (Brand == 10) nhGatewayPrintStats();
    Serial.println("#  (TX errors climbing / error passive on a port = nobody ACKs there: wiring, CAN H/L swapped, no termination or wrong baud rate)");
}
