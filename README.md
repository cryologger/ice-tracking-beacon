[![Firmware: GPL-3.0](https://img.shields.io/badge/firmware-GPL--3.0-blue.svg)](LICENSE)
[![Hardware: CC BY-SA 4.0](https://img.shields.io/badge/hardware-CC%20BY--SA%204.0-lightgrey.svg)](https://creativecommons.org/licenses/by-sa/4.0/)
![Release](https://img.shields.io/github/v/release/cryologger/ice-tracking-beacon)
![Issues](https://img.shields.io/github/issues/cryologger/ice-tracking-beacon)
[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.10522231.svg)](https://doi.org/10.5281/zenodo.10522231)

# Cryologger - Ice Tracking Beacon (ITB)

The Cryologger Ice Tracking Beacon (ITB) is a low-cost, open-source Iridium satellite beacon for tracking the drift of sea ice, icebergs, and ice islands, and the flow of floating glacier ice. This repository contains the hardware designs, firmware, and documentation for version 3 of the system, which has been deployed across the Canadian Arctic and Greenland since 2021.

<p align="center"><img src="Images/itb-banner.webp" width="100%" alt="Aerial view of an ice island surrounded by sea ice, with the sun low on the horizon"></p>

<p align="center"><a href="#motivation">Motivation</a> | <a href="#specifications">Specifications</a> | <a href="#how-does-it-work">How does it work?</a> | <a href="#deployments">Deployments</a> | <a href="#documentation">Documentation</a> | <a href="#citation">Citation</a> | <a href="#license">License</a></p>

## Motivation

Sea ice is in constant motion, and icebergs and ice islands calved from the glaciers of Greenland and the Canadian Arctic can drift for years. Their paths matter for marine navigation, offshore operations, and our understanding of how ice leaves the polar regions. Beacons placed directly on the ice provide the most reliable record of that drift, but the cost of commercial tracking beacons limits how many can be deployed, and therefore how much of the ice can be followed.

The Cryologger ITB is a [Cryologger](https://github.com/cryologger) design configuration built to make in situ ice tracking affordable. The system is based on the Arduino electronics platform, records its position and the conditions inside its enclosure every hour, and sends them home over the Iridium satellite network.

- Multi-year operation on a single battery, with no solar panel
- Proven through polar night and temperatures below −45 °C
- Near-real-time data, with intervals that can be changed remotely
- Off-the-shelf components on a custom carrier PCB that is simple to assemble
- Open-source hardware, firmware, and documentation

## Specifications

| Specification        | Details |
|:---------------------|:--------|
| Microcontroller      | Adafruit Feather M0 (SAMD21) |
| GNSS receiver        | Adafruit Ultimate GPS FeatherWing |
| Satellite telemetry  | Rock7 RockBLOCK 9603 Iridium Short Burst Data (SBD) transceiver |
| Sensors              | BME280 temperature, humidity, and pressure; LSM6DSOX + LIS3MDL pitch, roll, and relative heading; battery voltage |
| Sampling             | Hourly, transmitted every three hours (default) |
| Power system         | 7.2 V 38 Ah lithium thionyl chloride (Li-SoCl2) battery |
| Enclosure            | Nanuk 904 case |

## How does it work?

<p align="center"><img src="Images/itb-enclosure.webp" width="400" alt="Cryologger ITB electronics in a 3D-printed case inside an open orange Nanuk enclosure"></p>
<p align="center"><b>Figure 1.</b> A Cryologger ITB, with the carrier PCB and electronics in a 3D-printed case inside the Nanuk enclosure.</p>

### Data collection

1. The Cryologger ITB spends most of its time in deep sleep, with power to its GNSS receiver, sensors, and satellite transceiver switched off.
2. At each sampling interval, it wakes, acquires a GNSS position, synchronises its real-time clock, and measures its tilt, heading, internal temperature, humidity, pressure, and battery voltage.
3. Each sample is added to a queue in memory before the system returns to sleep.

### Data transmission

1. At each transmission interval, the queued samples are sent over the Iridium satellite network as a Short Burst Data (SBD) message. Samples that cannot be sent stay in the queue and are retried at the next interval (see [OPERATION.md](Documentation/OPERATION.md)).
2. Positions and sensor data are published on the [Cryologger data portal](https://www.cryologger.org/data/itb) in near real time.
3. The sampling and transmission intervals of each beacon can be changed remotely by sending it a message, without returning to the ice.

## Deployments

<p align="center"><img src="Images/itb-deployed.webp" width="600" alt="A Cryologger ITB in an orange case on a wooden cross-shaped frame on a snow-covered ice island at sunrise"></p>
<p align="center"><b>Figure 2.</b> A Cryologger ITB deployed on an ice island from the Milne Ice Shelf, 29 September 2025.</p>

Cryologger ITBs have been flown onto sea ice, icebergs, ice islands, and floating glacier ice by helicopter, most often from the Canadian Coast Guard research icebreaker CCGS <em>Amundsen</em>. Since 2021, their tracks have followed ice from the Arctic Ocean and Nares Strait south through Baffin Bay to Davis Strait, and can be explored on the [Cryologger data portal](https://www.cryologger.org/data/itb).

The beacons have proven to be durable. The longest record so far spans 1,098 days on a single battery, through three Arctic winters, and one beacon drifted 3,451 km from Smith Sound to southeastern Baffin Island.

### Petermann Glacier, Greenland

In August 2026, Petermann Glacier in northwest Greenland calved a 76.4 km² ice island, its largest loss of floating ice since 2012. Six Cryologger ITBs, designed and prepared by Adam Garbo, were deployed by helicopter from the CCGS <em>Amundsen</em> by Daniel Farinotti and Raphael Moser of ETH Zurich: four on the remaining floating tongue and two on the ice island (Figure 3).

<p align="center"><img src="Images/petermann-deployments.webp" width="700" alt="Sentinel-2 images showing two Cryologger ITBs on the Petermann ice island and four on the floating tongue of Petermann Glacier"></p>
<p align="center"><b>Figure 3.</b> Cryologger ITBs deployed on the Petermann ice island (left) and the floating tongue of Petermann Glacier (right). Basemap: Copernicus Sentinel-2 imagery, 1 September 2026 (ESA).</p>

On 11 September, the two beacons on the ice island began to move apart as it broke up beneath them (Figure 4). Both kept transmitting from separate fragments. The full story is on the [Cryologger blog](https://www.cryologger.org/blog/2026-09-uottawa-petermann).

<p align="center"><img src="Images/petermann-breakup.webp" width="700" alt="Sentinel-2 images of the Petermann ice island before and after it broke into dozens of fragments"></p>
<p align="center"><b>Figure 4.</b> The Petermann ice island on 10 September 2026 (left) and on 13 September 2026 after breaking into dozens of fragments (right). Basemap: Copernicus Sentinel-2 imagery.</p>

## Repository Contents

* **/Documentation** - Guides for assembling, programming, operating, and deploying the Cryologger ITB, including the bill of materials.
* **/Hardware** - KiCad PCB design files, Gerber files, and 3D-printable parts.
* **/Software** - Arduino firmware, testing code, and tilt-compensation calibration sketches.

## Documentation

* **[ASSEMBLY.md](Documentation/ASSEMBLY.md)** - Bill of materials and assembly of the Cryologger PCB, electronics, and battery.
* **[INSTALLATION.md](Documentation/INSTALLATION.md)** - Installing the Arduino IDE, board definitions, and libraries, and uploading the firmware.
* **[OPERATION.md](Documentation/OPERATION.md)** - Sampling and transmission intervals, the message queue, remote configuration, and LED indicators.
* **[DEPLOYMENT.md](Documentation/DEPLOYMENT.md)** - Testing and field deployment.

## Citation

If you use the Cryologger ITB in your research, please cite the Zenodo archive:

- Garbo A (2026) Cryologger Ice Tracking Beacon (v4.1.0). Zenodo. https://doi.org/10.5281/zenodo.10522231

```bibtex
@software{garbo_2026_cryologger_itb,
  title     = {Cryologger Ice Tracking Beacon},
  author    = {Garbo, Adam},
  publisher = {Zenodo},
  year      = {2026},
  version   = {v4.1.0},
  doi       = {10.5281/zenodo.10522231},
  url       = {https://doi.org/10.5281/zenodo.10522231}
}
```

The previous versions of the Cryologger ITB (v1.0 and v2.0) were described in:

- Garbo A and Mueller D (2024) Cryologger Ice Tracking Beacon: a low-cost, open-source platform for tracking icebergs and ice islands. *Sensors* **24**(4), 1044. https://doi.org/10.3390/s24041044

## Support

Questions, bug reports, and suggestions are welcome via [GitHub Issues](https://github.com/cryologger/ice-tracking-beacon/issues). Contributions to the firmware, hardware, and documentation are also welcome.

## License

Cryologger firmware is licensed under the [GNU General Public License v3.0](LICENSE), and hardware and documentation under [Creative Commons Attribution-ShareAlike 4.0](https://creativecommons.org/licenses/by-sa/4.0/).

Copyright © Adam Garbo

## Acknowledgements

This project would not have been possible without the designs, software, and tutorials provided by the open-source community.

Cheers,

**Adam Garbo**
