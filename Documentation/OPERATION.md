# Operation

The programming logic of the Cryologger ITB optimises sleep and wake cycles to minimise overall power consumption. The sampling and transmission intervals are set in the firmware before deployment and can be changed remotely once deployed.

## Contents

- [Sampling and Transmission](#sampling-and-transmission)
- [Configuration](#configuration)
- [Watchdog Timer](#watchdog-timer)
- [LED Blink Patterns](#led-blink-patterns)

## Sampling and Transmission

When initially powered on, the system attempts to acquire a signal from the GNSS receiver and synchronises the RTC with the current date and time. It then collects and transmits its first sample immediately, confirming the beacon is working before it is left on the ice, sets an alarm for the next hour, and enters a low-power, deep-sleep mode. When the alarm triggers, the system wakes, records the time, and acquires a GNSS position. Next, measurements of all onboard sensors are collected. These data are stored into memory and when the transmission interval has been met, the system attempts to transmit the data using the RockBLOCK satellite transceiver. The software then disables power to all components, sets the next alarm, and returns to sleep (Figure 1).

<p align="center"><img src="../Images/flowchart.webp" width="400" alt="Flowchart: power-on or reset; initialisation; log sample; if a transmission is due, transmit the newest samples; deep sleep until the alarm, then log the next sample"></p>
<p align="center"><b>Figure 1.</b> Simplified flowchart of Cryologger ITB operation. The first sample is transmitted immediately after power-on.</p>

**Table 1.** Sampling modes.
| Mode | Description |
|------|-------------|
| **Hourly** *(default)* | Samples every N hours |
| **Daily** | Samples once per day |
| **Minute** | Samples every N minutes, for testing |

### Failed Transmissions

Each sample is stored in a message queue in memory that holds up to 100 samples. When the transmission interval is reached, the system sends the most recent samples, up to 10 per transmission.

- If the transmission succeeds, the samples sent are removed from the queue.
- If it fails, for example when no satellites are in view, nothing is removed. The samples stay in the queue and the system tries again at the next transmission interval.
- The newest samples are always sent first. Any backlog left after a failure is sent in later transmissions, as space allows.
- If the queue fills during a long outage, the oldest samples are overwritten (Figure 2).

<p align="center"><img src="../Images/message-queue.svg" width="700" alt="Flow diagram: each new sample enters the message queue; at the transmission interval the newest samples are sent; if sent they are removed from the queue, otherwise they are kept for the next attempt; when the queue is full the oldest sample is overwritten"></p>
<p align="center"><b>Figure 2.</b> How samples are stored, transmitted, and removed from the message queue.</p>

The duration and result of each transmission attempt are recorded in the next sample, so failed attempts can be identified once the beacon is back in contact.

## Configuration

The settings of each Cryologger ITB are defined in the firmware ([`cryologger_itb.ino`](../Software/Arduino/cryologger_itb/cryologger_itb.ino)) before uploading:

```c++
// Device identifier
#define SERIAL_NUMBER "ITB_26_TST"  // Unique identifier

// Rolling alarm parameters
#define ALARM_MODE HOURLY        // Alarm mode (MINUTE, HOURLY, DAILY)
#define ALARM_INTERVAL_DAY 0     // Alarm day interval (1 day)
#define ALARM_INTERVAL_HOUR 1    // Alarm hour interval (1-23 hours)
#define ALARM_INTERVAL_MINUTE 0  // Alarm minute interval (1-59 minutes)

// Transmission parameters
#define TRANSMIT_INTERVAL 3  // Messages included per Iridium TX (Limit: 340 bytes)
```

If the RockBLOCK is v3.F or higher, also set `ROCKBLOCK_VERSION_3F` to `true`.

### Remote Configuration

Once deployed, the sampling mode, sampling interval, and transmission interval can be changed by sending a message to the beacon, which is received during its next successful transmission. Values outside the accepted ranges are ignored. The same message can also be used to force a system reset.

## Watchdog Timer

A watchdog timer resets the system if the firmware stops responding for about 80 seconds, so the beacon can recover from a fault without anyone on site.

## LED Blink Patterns

**Table 2.** LED blink patterns and associated description.
| Pattern | Description |
|---------|-------------|
| 4 slow blinks (0.5 s)<sup>1</sup> | Powered on; time to open the Serial Monitor |
| 10 rapid blinks (0.1 s) | Setup complete |
| 4 blinks (0.25 s) | Woken from sleep to take a sample |
| 5 rapid blinks (0.1 s) | GNSS position acquired |
| Continuous slow blinking (1 s) | Searching for a GNSS position or attempting Iridium transmission |
| 10 blinks (0.25 s) | Transmission successful |
| 5 slow blinks (1 s) | Transmission failed |
| No blinks after a transmission attempt | RockBLOCK did not start |
| Solid on | Forced system reset in progress |
| Brief flash every 8 s<sup>1</sup> | Sleeping normally |

<sup>1</sup>Only when `DEBUG` is set to `true` in the firmware.
