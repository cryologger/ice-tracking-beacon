# Deployment

This guide describes how to prepare, test, and deploy a Cryologger ITB on an iceberg or ice island.

<div align="center">

<img src="../Images/itb-deployment.webp" width="600">

**Figure 1.** Deploying a Cryologger ITB on an ice island, 12 September 2025.

</div>

## Contents

- [Preparation](#preparation)
- [Testing](#testing)
- [Powering On](#powering-on)
- [On the Ice](#on-the-ice)
- [What to Record](#what-to-record)

## Preparation

- [ ] Upload the firmware (see [INSTALLATION.md](INSTALLATION.md)).
- [ ] Set the unique identifier and settings of each beacon (see [OPERATION.md](OPERATION.md#configuration)).
- [ ] Inspect the Nanuk enclosure, electronics, and battery for damage.
- [ ] Attach the Phoenix Contact connector to the battery (see [Battery Assembly](ASSEMBLY.md#battery-assembly)).
- [ ] Build the wooden frame, made of two lengths of lumber that cross in the middle.

<!-- To do: lumber size and lengths, how the pieces are joined, and how the case is tied on. -->

## Testing

### Initial Test

Test each beacon on its own to confirm that it can send a message.

- [ ] Connect the beacon to a computer with a micro-USB cable, then connect the battery.
- [ ] Open the Serial Monitor in the Arduino IDE and watch the sensors initialise and the first transmission go out.
- [ ] Save the serial output to a text file named `cryologger_itb_YYYY_X.txt`, where YYYY is the year and X is the unit number.
- [ ] Note any errors.

### Long-Duration Test

Next, run all of the beacons together outdoors for at least 24 hours, and ideally for up to a week.

- [ ] Place the beacons where they have a good view of the sky (Figure 2).
- [ ] On a ship, lash the enclosures together with rope and tie them off to the deck so they cannot roll or blow away.
- [ ] Power on the beacons one at a time, and note the time each one was turned on.
- [ ] Check that data from every beacon are arriving on the [Cryologger data portal](https://www.cryologger.org/data/itb).

<div align="center">

<img src="../Images/itb-testing-3.webp" width="600">

**Figure 2.** A Cryologger ITB on its wooden frame being tested on the helicopter deck of the CCGS <em>Amundsen</em> before deployment, September 2025.

</div>

## Powering On

The cord that holds the enclosure to the frame passes over the lid, so power on the beacon before tying it down.

- [ ] Connect the battery and watch the LED (Table 1).
- [ ] Wait for the 10 blinks that confirm the first transmission was successful.
- [ ] Close and latch the enclosure.
- [ ] Tie the enclosure to the centre of the wooden frame.

<!-- To do: whether this is done aboard the ship or on the ice. -->

**Table 1.** LED blink patterns in the order they appear after the battery is connected.

| Pattern | Description |
|:--------|:------------|
| Continuous slow blinking | Searching for a GNSS position |
| 5 rapid blinks | GNSS position acquired and clock synchronised |
| 10 rapid blinks | Setup complete |
| Continuous slow blinking | Searching for a GNSS position |
| 5 rapid blinks | GNSS position acquired for the first sample |
| Continuous slow blinking | Attempting transmission |
| 10 blinks | Transmission successful |

If the slow blinking stops without the 10 blinks, the transmission was not successful. The sample is kept, and the beacon tries again at its next transmission interval (see [OPERATION.md](OPERATION.md#failed-transmissions)).

## On the Ice

Assess each iceberg from the air before landing. Icebergs that are safe to land on are generally tabular in shape (Figure 3). Avoid icebergs with cracks, ridges, or melt features.

<div align="center">

<img src="../Images/ice-island-2025.webp" width="600">

**Figure 3.** A tabular ice island instrumented with a Cryologger ITB, 20 September 2025.

</div>

Once a safe landing site has been found:

- [ ] Set the beacon down with its lid facing up and a clear view of the sky (Figure 4).
- [ ] Take photos of the beacon and its surroundings.
- [ ] Record the details of the deployment (Table 2).

<!-- To do: whether the frame is anchored or dug in. -->

<div align="center">

<img src="../Images/itb-ice-island.webp" width="600">

**Figure 4.** A Cryologger ITB deployed on the ice island in Figure 3, 20 September 2025.

</div>

## What to Record

Observations made on the day help to interpret the drift data later on. Record the following for every beacon (Table 2).

**Table 2.** Information to record for each deployment.

| Item | What to record |
|:-----|:---------------|
| Beacon | Unique identifier |
| Date | Date and time of deployment (UTC) |
| Location | Latitude and longitude |
| Freeboard | Height of the iceberg above the water, from the helicopter altimeter |
| Size and shape | Waterline length and overall geometry |
| Surface | Surface conditions and structural features, such as cracks and ridges |
| Photos | A full circle of aerial photos around the iceberg, when weather allows |
