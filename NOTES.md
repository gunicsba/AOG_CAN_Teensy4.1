# Notes

Findings from CAN logs and tractors that are worth keeping, but are not user instructions. For those see the [README](README.md).

Each entry separates what was seen from what is a guess. Add new entries at the top, with a date.

## Starting the valve calibration: Claas (PVED-CL) and New Holland (PVED-CLS)

2026-12-30

**In short:** the Claas calibration is already on the web page (PVED tab), but its start command is not confirmed on a tractor. The New Holland log does not help with that: the two valves speak different protocols, and the start is missing from the log.

> **Do not send the New Holland frames to a Claas.** The valve moves the wheels by itself during a calibration.

### Claas, PVED-CL

| Step | Frame | State |
|---|---|---|
| Enter calibration mode | `0F A8 58` | Confirmed on an Arion: the PVED answered `0F AA 55` |
| Start the auto-calibration | `0F B6` + search start, increment, threshold, timeout | **Not confirmed** |
| Source address of the start | MMI address (parameter 64005, default 0xFC) or 0xFD | **Not known** which one is accepted. The page offers both |
| Progress | `0F B7` | The status codes are not known. The page shows them raw |

Frame layout, checks and default values: "Valve auto-calibration" in the [README](README.md).

Next test on the tractor:

1. Calibrate the wheel angle sensor (WAS) first. The Arion we looked at still had the default values (AD1 100 / 500 / 900).
2. Read and back up the parameters on the PVED tab.
3. Solid surface, wheels straight, engine running, nobody near the wheels. According to Danfoss, touching the steering wheel aborts the calibration. Do not rely on it as the only stop.
4. Start a CAN recording **before** entering calibration mode.
5. Enter calibration mode, then start. If nothing happens, try the other source address.
6. Switch the PVED off and on. It stays in calibration mode until then.

If `0F B6` does not work from either address, record a calibration done with the Claas dealer tool, from before the start button is pressed.

### New Holland, PVED-CLS

Source: `NH_PVED_calibration.trc`, 2026-12-16 (not in this repository). The first 201 s are missing, and **the start command with them**. It is not in the other New Holland logs either.

The device at 0x13 talks to the valve at 0x08: requests on `18EF0813`, answers on `18EF1308`. The meanings are our reading of the log, not Danfoss documentation.

| Frame | Probable meaning |
|---|---|
| `91 FF ss pp xx xx tt tt` | Status from the valve. `ss`: phase. `pp`: progress in %, seen as 0, 20, 40, 60, 80, 100. `xx xx`: spool position, u16 LE, centre 1000. `tt tt`: probably the sweep time in 0.1 s |
| `90 FF FF FF FF FF FF FF` | Sent by 0x13 after 100 %, probably accept or finish |
| `96 A5 A5 FF FF FF FF FF` | Sent by 0x13 0.16 s later. The valve answers `97` and claims its addresses again about 2.5 s later, so probably a restart |
| `86 nn aa aa` / `87 nn aa aa vv…` | Parameter read and answer. `nn`: bytes, `aa aa`: address, u16 LE |

**Result:** the last spool positions were 901 and 1099. After the restart, the closed loop dead-bands read P3166 = -99 and P3168 = +99, which is the same distance from 1000. So the calibration was saved. The part in the log, from 0 % to 100 %, took about 97 s.

**Next time:** start the recording before pressing the calibration button, so that the start command is in it.
