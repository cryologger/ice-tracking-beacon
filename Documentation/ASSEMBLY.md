# Assembly

This guide covers the assembly of a Cryologger ITB, from the bill of materials to the Cryologger PCB and battery.

The Cryologger ITB is based on the open-source Arduino platform and built using low-cost, do-it-yourself electronics that can be easily modified to meet the needs of the end-user. An Adafruit Feather M0 controls the system, an Adafruit Ultimate GPS FeatherWing provides the GNSS position, and a Rock7 RockBLOCK 9603 transmits the data over the Iridium satellite network. The components are mounted on a custom carrier PCB that is designed to greatly simplify the assembly process (Figures 1 and 2). The PCB was designed in KiCad and fabricated by JLCPCB.

- 3.3 V power is provided directly from a Pololu 3.3 V step-down voltage regulator, bypassing the Feather M0's onboard AP2112 LDO regulator.
- A dedicated Pololu 5 V step-down voltage regulator powers the RockBLOCK Iridium transceiver.
- The SAMD21's internal real-time clock (RTC) is used for all timekeeping and alarm functionality, with periodic time synchronisations with the GNSS.
- The temperature/pressure and IMU sensors are powered directly through SAMD21 GPIO pins, allowing for power to be completely removed during sleep.
- A 10 MΩ + 1 MΩ resistor divider is used to measure the battery voltage.

Once assembled, see [INSTALLATION.md](INSTALLATION.md) to upload the firmware and [DEPLOYMENT.md](DEPLOYMENT.md) for testing and field deployment.

<div align="center">

<img src="../Images/block-diagram.webp" width="600">

**Figure 1.** Block diagram of the principal components of the Cryologger ITB.

</div>

<div align="center">

<img src="../Images/itb-electronics.webp" width="600">

**Figure 2.** Assembled Cryologger ITB electronics in the 3D-printed case inside the Nanuk enclosure.

</div>

## Contents

- [Bill of Materials](#bill-of-materials)
- [3D-Printed Parts](#3d-printed-parts)
- [PCB](#pcb)
- [PCB Assembly](#pcb-assembly)
- [Battery Assembly](#battery-assembly)

## Bill of Materials

**Table 1.** Recommended tools required for the assembly of a Cryologger ITB v3.2.
| Tool | Recommended Product |
| --- | --- |
| Soldering iron | [Hakko FX-888D Digital Soldering Station](https://hakkousa.com/fx-888d-digital-soldering-station.html) |
| Solder | [SparkFun Solder - 1/4lb Spool (0.020") Special Blend](https://www.sparkfun.com/products/10242) |
| Side cutter | [Hakko CHP-170 Micro Cutter](https://hakkousa.com/chp-170-micro-cutter.html) |
| Pliers | [Hakko CHP PN-2001 Pointed Nose Pliers](https://hakkousa.com/products/chp-tools/chp-hand-tools/chp-pn-2001-pointed-nose-pliers.html) |
| Screwdriver | Phillips head screwdriver |
| Screwdriver | Flat head screwdriver |
| PCB cleaning brush | [ESD-Safe PCB Cleaning Brush](https://www.adafruit.com/product/1209) |
| PCB cleaning solution | Deionised (DI) water |

**Table 2.** Bill of materials for components used in the Cryologger ITB v3.2. <sup>1</sup>Denotes optional component. <sup>2</sup>Required only for RockBLOCK 9603 v3.F and higher.
| Component | Product | Quantity |
| --- | --- | :---: |
| PCB | [Custom Cryologger Printed Circuit Board](https://jlcpcb.com) | 1 |
| Satellite transceiver | [Rock7 RockBLOCK 9603](https://www.groundcontrol.com/us/product/rockblock-9603-compact-plug-and-play-satellite-transmitter/) | 1 |
| Satellite antenna<sup>1</sup> | [Maxtena M1621HCT-P-SMA](https://maxtena.com/Products/SATCOM-Solutions/Iridium-Solutions/Iridium-Antennas/External-Iridium-Antennas/M1621HCT-P-SMA) | 1 |
| Microcontroller | [Adafruit Feather M0 Basic Proto](https://www.adafruit.com/product/2772) | 1 |
| GNSS receiver | [Adafruit Ultimate GPS FeatherWing](https://www.adafruit.com/product/3133) | 1 |
| IMU | [Adafruit LSM6DSOX + LIS3MDL - Precision 9 DoF IMU](https://www.adafruit.com/product/4517) | 1 |
| Sensor | [Adafruit BME280 Temperature Humidity Pressure Sensor](https://www.adafruit.com/product/2652) | 1 |
| Voltage regulator | [Pololu D36V6F3 3.3V 600mA Step-Down Voltage Regulator](https://www.pololu.com/product/3791) | 1 |
| Voltage regulator | [Pololu D36V6F5 5V 600mA Step-Down Voltage Regulator](https://www.pololu.com/product/3792) | 1 |
| Resistor | [10 M 1% 0.6 W resistor](https://www.mouser.ca/ProductDetail/594-MBB02070C1005FCT) | 1 |
| Resistor | [1 M 1% 0.6 W resistor](https://www.mouser.ca/ProductDetail/594-B0207C1M000F5T) | 1 |
| Capacitor | [0.1 uF Capacitor](https://mou.sr/481ILov) | 1 |
| MOSFET<sup>2</sup> | Microchip TN0702N3-G N-Channel MOSFET | 1 |
| Power connector | [Phoenix Contact MSTB 2,5/ 2-ST-5,08 - 1757019](https://mou.sr/47HAA0B) | 1 |
| Power connector | [Phoenix Contact MSTBA 2,5/ 2-G-5,08 - 1757242](https://mou.sr/3R27Ick) | 1 |
| Connector | [Molex PicoBlade PCB Header](https://mou.sr/3qLrmgc) | 1 |
| Connector | [Molex PicoBlade Crimp Housing](https://mou.sr/3lXOY2x) | 2 |
| Cable assembly | Molex PicoBlade Pre-crimped Jumper Wires | 5 |
| Headers | Short male headers | As needed |
| Standoffs | Standoffs for mounting the RockBLOCK 9603 | As needed |
| Enclosure | [Nanuk 904](https://nanukcases.ca/products/nanuk-904) | 1 |
| Battery | [Tadiran TLP93121](https://www.tadiranbat.com/assets/tlp-93121-b-al1.pdf) | 1 |

### 3D-Printed Parts

The following parts can be 3D printed from the STL files in [/Hardware/3D Printing](../Hardware/3D%20Printing) (Table 3).

**Table 3.** 3D-printed parts for the Cryologger ITB enclosure.
| Part | File |
| --- | --- |
| Case | `case_v3.2.stl` |
| Cover | `cover_v3.1.stl` |

<!-- To do: purpose of each part. -->

## PCB

The KiCad design files are in [/Hardware/KiCad](../Hardware/KiCad), with PDF copies of the [schematic](../Hardware/KiCad/Schematics/cryologger_itb_schematic_v3.2.pdf) and [PCB layout](../Hardware/KiCad/Schematics/cryologger_itb_pcb_v3.2.pdf). The Gerber files for ordering the PCB are in [/Hardware/Gerber/v3.2](../Hardware/Gerber/v3.2).

<div align="center">

<img src="../Images/itb-pcb-front.webp" width="600">

**Figure 3.** 3D rendering of the Cryologger ITB v3.2 carrier board designed in KiCad.

</div>

## PCB Assembly

### Step 1: Install the Molex Connector
- Solder the Molex PicoBlade header to the PCB (Figure 4).

<div align="center">

<img src="../Images/pcb-molex.webp" width="600">

**Figure 4.** Location of the Molex PicoBlade header.

</div>

### Step 2: Install the MOSFET or Bridge the Solder Jumper
- How the RockBLOCK On/Off pin is connected depends on the RockBLOCK 9603 hardware version, which is printed on the antenna side of the RockBLOCK.
- **v3.F and higher:** Solder the TN0702 N-channel MOSFET (Q1) to the PCB (Figure 5), matching the flat face of the MOSFET to the flat side of the silkscreen outline. Leave JP1 open, and set `ROCKBLOCK_VERSION_3F` to `true` in the firmware (see [OPERATION.md](OPERATION.md)).
- **v3.D and lower:** Do not install the MOSFET. Instead, bridge the JP1 solder jumper on the back of the PCB with solder (Figure 5).

<div align="center">

<img src="../Images/pcb-fet.webp" width="600">
<img src="../Images/pcb-jumper.webp" width="600">

**Figure 5.** Location of the MOSFET (Q1) on the front of the PCB (top) and the JP1 solder jumper on the back (bottom).

</div>

### Step 3: Install the Resistor Voltage Divider
- Solder the resistors and capacitor to the PCB (Figure 6).
- The resistors differ in value, so check each one before soldering:
  - R1 = 10 MΩ
  - R2 = 1 MΩ

<div align="center">

<img src="../Images/pcb-divider.webp" width="600">

**Figure 6.** Location of the resistor voltage divider (R1 and R2) and capacitor (C1).

</div>

### Step 4: Install the Voltage Regulators and Power Connector
- Solder the Pololu 3.3 V and 5 V step-down voltage regulators and the Phoenix Contact power connector to the PCB (Figure 7).
- Make sure the 3.3 V regulator is in the 3V3 position and the 5 V regulator is in the 5V position.

<div align="center">

<img src="../Images/pcb-power.webp" width="600">

**Figure 7.** Locations of the Pololu voltage regulators and Phoenix Contact power connector.

</div>

### Step 5: Test the Power Supply
- Connect a stable 7.2–12 V power supply to the power connector.
- Using a multimeter, confirm that 3.3 V and 5 V are present on the PCB.

### Step 6: Solder the Male Headers
- Solder short male headers into the PCB for the sensor, IMU, GNSS, and microcontroller (Figure 8).

<div align="center">

<img src="../Images/pcb-headers.webp" width="600">

**Figure 8.** Locations of the male headers to be soldered to the PCB.

</div>

### Step 7: Solder the Adafruit Components
- Place the BME280, IMU, Ultimate GPS FeatherWing, and Feather M0 onto the male headers and solder them (Figure 9).

<div align="center">

<img src="../Images/pcb-adafruit.webp" width="600">

**Figure 9.** Locations of the Adafruit components.

</div>

### Step 8: Install the RockBLOCK 9603
- Install the standoffs, then mount the RockBLOCK 9603 (Figure 10).

<div align="center">

<img src="../Images/pcb-rockblock.webp" width="600">

**Figure 10.** Location of the RockBLOCK 9603.

</div>

### Step 9: Clean the Solder Flux Residue
- Using the PCB cleaning brush and deionised water, scrub all of the soldered connections on the PCB.

### Step 10: Dry the Board
- Dry the board thoroughly before applying power.

### Step 11: Test
- Upload the firmware and test the system (see [INSTALLATION.md](INSTALLATION.md) and [DEPLOYMENT.md](DEPLOYMENT.md)).

## Battery Assembly

The Cryologger ITB uses a 7.2 V 38 Ah lithium thionyl chloride (Li-SoCl2) battery. The battery is not terminated from the factory and requires a Phoenix Contact PCB connector to be attached.

**Warning:** This battery has an extremely high energy density and care must be given to avoid shorting the black and red wires.

- Begin by stripping approximately 7 mm from the end of the red (+) and black (-) wires
- Insert each wire into the Phoenix Contact PCB connector one at a time
- Tighten the screw using sufficient force to ensure the wire cannot be pulled out of the connector
- Ensure no bare wire can be seen sticking out of the PCB connector
- Triple check that the red (+/right) and black (-/left) wires are in the correct positions before plugging in the battery
  - The PCB is also marked with -/+ and can be used to confirm the correct orientation

<div align="center">

<img src="../Images/itb-battery.webp" width="600">

**Figure 11.** Battery with the Phoenix Contact PCB connector attached.

</div>
