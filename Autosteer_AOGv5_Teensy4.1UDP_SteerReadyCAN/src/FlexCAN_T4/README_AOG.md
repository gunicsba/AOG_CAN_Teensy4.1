# FlexCAN_T4 - patched copy

Copy of the FlexCAN_T4 that ships with Teensyduino 1.57.3 (MIT licence, Antonio Brewer, see LICENSE),
with the transmit fixes of AgIsoStack++ taken over unchanged:

- `write()` races the transmit interrupt and a sequential `write()` jumps ahead of queued frames, so frames
  are lost or sent out of order: Open-Agriculture/AgIsoStack-plus-plus issue #986, fix PR #987 (2026-12-08).
  Also reported upstream: tonton81/FlexCAN_T4 issue #78.
- `events()` sends one queued frame per free mailbox: AgIsoStack++ issue #988, fix PR #989.

Only adaptation: in this version `struct2queueTx()` returns nothing, so a queued frame returns -1 as before.
`FlexCAN_T4.tpp`, `FlexCAN_T4FD.tpp` and `FlexCAN_T4FDTimings.tpp` include `"FlexCAN_T4.h"` (this copy) instead of `<FlexCAN_T4.h>`.
The sketch includes it as `#include "src/FlexCAN_T4/FlexCAN_T4.h"`.

## AOG addition (off by default)

Not from AgIsoStack++, only used by the New Holland 2026 gateway (zNH2026.ino), which must never send old frames:

- `setTxMaxAge(ms)`: `struct2queueTx()` stores the queue time (millis, 16 bit) in the frame's `timestamp`
  (not sent on the bus). Before the front frame is loaded into a mailbox (TX complete interrupt, `events()`),
  `dropStaleTx()` drops the frames older than `ms`. 0 = off, the default, then nothing changes.
- `flushTX()`: drops the TX queue and sets every pending TX mailbox back to INACTIVE (as `writeTxMailbox()`
  does), with this bus's interrupt off. For a bus that does not take frames (no ACK, bus off).
- `getTxDropped()`: frames dropped by both.
- `getFifoWarnings()` / `getFifoOverflows()`: the interrupt counts the RX FIFO "almost full" (IFLAG bit 6) and
  "overflow, frame lost" (IFLAG bit 7) flags it used to clear silently. Diagnostics only.
