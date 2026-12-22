# Installation

This guide provides step-by-step instructions on installing the Arduino IDE and required board definitions and libraries, which are necessary for uploading the firmware to the Cryologger ITB.

## Installing the Cryologger Firmware

### Step 1: Download Arduino IDE
- Navigate to https://www.arduino.cc/en/software and download the latest version of the Arduino IDE (2.x)

### Step 2: Add Additional Boards Manager URL
- In the Arduino IDE navigate to: File > Preferences (on macOS: Arduino IDE > Settings)
- Add the following URL to "Additional boards manager URLs":
```
https://adafruit.github.io/arduino-board-index/package_adafruit_index.json
```
- Also during this step, check the "compile" and "upload" boxes for "Show verbose output during" and change "Compiler warnings" to "All"

<div align="center">

<img src="../Images/arduino-ide-preferences.webp" width="600">

</div>

### Step 3: Install Board Definitions
- Navigate to: Tools > Board > Boards Manager, or click the Boards Manager icon in the left sidebar
- Search for: SAMD Boards
- Select and install version: Arduino SAMD Boards v1.8.14
- Select and install version: Adafruit SAMD Boards v1.7.17

<div align="center">

<img src="../Images/arduino-ide-boards.webp" width="500">

</div>

### Step 4: Install Libraries
The Cryologger ITB requires nine external libraries. These can either be downloaded using the Arduino IDE's Library Manager (requires Internet connection), or directly from GitHub.

- Navigate to: Tools > Manage Libraries, or click the Library Manager icon in the left sidebar
- Search for and install the following libraries:

**Table 1.** Libraries required by Cryologger ITB. Last updated 2026-06-28.
| Library                 | Version | GitHub Repository                                                   |
|-------------------------|:-------:|---------------------------------------------------------------------|
| Adafruit BME280 Library |  2.3.0  | https://github.com/adafruit/Adafruit_BME280_Library                 |
| Adafruit LIS3MDL        |  1.2.5  | https://github.com/adafruit/Adafruit_LIS3MDL                        |
| Adafruit LSM6DS         |  4.7.4  | https://github.com/adafruit/Adafruit_LSM6DS                         |
| Adafruit Unified Sensor |  1.1.15 | https://github.com/adafruit/Adafruit_Sensor                         |
| Arduino Low Power       |  1.2.2  | https://github.com/arduino-libraries/ArduinoLowPower                |
| IridiumSBD              |  3.1.0  | https://github.com/sparkfun/SparkFun_IridiumSBD_I2C_Arduino_Library |
| RTCZero                 |  1.6.0  | https://github.com/arduino-libraries/RTCZero                        |
| Time                    |  1.6.1  | https://github.com/PaulStoffregen/Time                              |
| TinyGPSPlus             |  1.0.3  | https://github.com/mikalhart/TinyGPSPlus                            |

<div align="center">

<img src="../Images/arduino-ide-library.webp" width="500">

</div>

### Step 5: Download Firmware
The Cryologger ITB firmware is made available on the following GitHub repository:
- https://github.com/cryologger/ice-tracking-beacon
- Click on "Releases" and download the "Source code (zip)" file of the latest release

### Step 6: Connect Hardware & Configure Port Settings
- Connect the Adafruit Feather M0 via a micro-USB cable
- In the Arduino IDE navigate to: Tools > Board > Adafruit SAMD Boards > Adafruit Feather M0 (SAMD21)
- Navigate to: Tools > Port and select the port of the connected board (on macOS: `/dev/cu.usbmodem…`; on Windows: `COMx`)
- Alternatively, click the board dropdown in the toolbar and choose "Select other board and port" to select both at once

<div align="center">

<img src="../Images/arduino-ide-board-port.webp" width="600">

</div>

### Step 7: Verify Firmware
- In the Arduino IDE navigate to: File > Open, and open the `cryologger_itb.ino` file in the /Software/Arduino/cryologger_itb folder of the downloaded repository
- Set the unique identifier and settings of the beacon before uploading (see [OPERATION.md](OPERATION.md#configuration))
- Click on the checkmark (Verify) in the upper left corner of the Arduino IDE window
- Watch the Output panel for any compilation errors

### Step 8: Upload Firmware
- Once the firmware has compiled successfully, click on the right-pointed arrow (Upload) to upload it
- Watch the Output panel for compilation errors and/or success messages
- If no errors are presented, the firmware has been successfully uploaded

<div align="center">

<img src="../Images/arduino-ide-upload.webp" width="600">

</div>

### Step 9: Observe Serial Monitor
- After successfully uploading the firmware, click on the magnifying glass in the top right-hand corner to open the Serial Monitor
- Click on the baud dropdown in the Serial Monitor panel and select 115200 baud
- Ensure the sampling and transmission settings are correct

<div align="center">

<img src="../Images/arduino-ide-serial-monitor.webp" width="600">

</div>

- At power-on, the system information is displayed, including the unique identifier (`Serial:`) and firmware version, followed by the configuration settings:
```
--------------------------------------------------------------------------------
System Information
--------------------------------------------------------------------------------
Serial:           ITB_26_TST
Firmware Version: 4.1.0
Hardware Version: 3.2
Datetime:         2026-12-31 12:30:45
Battery:          7.21
Free Ram:         21619
--------------------------------------------------------------------------------
System Configuration
--------------------------------------------------------------------------------
Alarm Mode:         HOURLY
Alarm Interval:     1 hour(s)
Transmit Interval:  3
Reset Flag:         0
--------------------------------------------------------------------------------
```

## Next Steps
- Next to be covered is the detailed operation of the Cryologger ITB, including the sampling and transmission intervals and remote configuration
- This information is made available in [OPERATION.md](OPERATION.md)
