# OpenEarable 2 - Firmware

[OpenEarable](openearable.com) is the world's first fully open-source AI platform for ear-based sensing applications with true wireless audio. Packed with an unprecedented array of high-precision sensors, OpenEarable redefines what's possible in wearable tech. Designed for both development and research applications, OpenEarable is modular, reconfigurable, and built for the future.
<br/><br/><br/>
<img width="1323" height="568" alt="image" src="https://github.com/user-attachments/assets/ab4e2b0e-9645-4428-975f-466c7ef2f13b" />


## Table of Contents

1. [Setup](#setup)

2. [Main-board communication test](#main-board-communication-test)

3. [Contributing](#contributing)

4. [Battery States](#battery-states)

5. [Connection States](#connection-states)
   
6. [SD Card](#sd-card)

7. [Citing](#citing)


## Setup
1. **Install Visual Studio Code (VS Code)**  
   - Download and install from [https://code.visualstudio.com](https://code.visualstudio.com).

2. **Install the J‑Link Software and Documentation Package**
   - Download and install from [https://www.segger.com/downloads/jlink/](https://www.segger.com/downloads/jlink/).
     
3. **Install nRF-Util**  
   - Download from [nRF Util – Nordic Semiconductor](https://www.nordicsemi.com/Products/Development-tools/nRF-Util).
   - Add `nrfutil` to your system's `PATH` environment variable.

4. **Install the nRF Connect for VS Code Extension**  
   - Open VS Code.
   - Go to the Extensions tab and install **"nRF Connect for VS Code"**.
   - Install all required dependencies when prompted.

5. **Install the Toolchain via nRF Connect**  
   - Open the **nRF Connect** tab in VS Code.
   - Click **"Install Toolchain"**.
   - Select and install **version 3.4.1**.

6. **Install the nRF Connect SDK**  
   - In the **nRF Connect** tab, select **"Manage SDK"**. 
   - Install **SDK version 3.4.1**.

7. **Clone or Update the Firmware Repository and Open It in VS Code**
   - For a new checkout, clone the repository together with its submodules:
     ```bash
     git clone --recurse-submodules https://github.com/OpenEarable/open-earable-2.git
     ```
   - If the repository is already checked out, initialize or update its submodules from the repository root:
     ```bash
     git submodule update --init --recursive
     ```
   - The `protocol` submodule provides the generated C sources in `protocol/generated/c` that are required during CMake configuration.
   - Use `File > Open Folder` or drag-and-drop the firmware directory into VS Code.
   - OR in the **APPLICATIONS** section of the nRF Connect tab:
     - Select `Open Exisiting Application`.
     - Select the `open-earable-2` directory.

8. **Configure the Application Build**
   - If not already open, navigate to the nrfConnect extension tab in VSCode.
   - In the **APPLICATIONS** section of the nRF Connect extension tab:  
     - Select the `open-earable-2` application.  
     - Click **"+ Add build configuration"** to set up a new build.
     - Select the SDK version 3.4.1, toolchain version 3.4.1, and `openearable_v2/nrf5340/cpuapp` as board target.
     - After switching SDK versions, use a new build directory or a pristine build.
     - The firmware manifest pins nRF Connect SDK **v3.4.1** (Nordic Zephyr **4.4.2**). Use the matching **v3.4.1 Nordic toolchain**; CI uses **Zephyr SDK 1.0.1**.
     - To build **with FOTA** (firmware over-the-air update functionality):
       - Leave the `Base configuration files (Kconfig fragments)` dropdown empty.
       - as `Extra CMAKE arguments` set `-DFILE_SUFFIX="fota"`.
       - as `Build directory` name set `build_fota`.
     -  To build **without FOTA**:
        - Select `prj.conf` as the `Base configuration files (Kconfig fragments)`.
        - Do not set any of the FOTA flags described above.
   - **Migrating from SDK 3.0.1:** use a full wired sysbuild flash, including MCUboot, the network-core bootloader, and both core images. SDK 3.4.1 replaces Partition Manager with fixed devicetree partitions at the same addresses. Its FOTA configuration uses overwrite-only updates, so it does not provide automatic rollback. An OTA-only migration using the older bootloader has not been validated.
    
9. **J-Link Setup**
   - Wire your J-Link to the debugging breakout PCB as shown below.
   ![image](https://github.com/user-attachments/assets/2eeec41e-6be1-4a4f-b986-7d9a07b0f8e5)
   - If you do not own a J-Link yet, here are a few options (do **NOT** use J-Link clones, they will not work and are illegal!):
      - [J-Link EDU Mini](https://mou.sr/3LrwiVe) (available to educational institutions, private persons, and students) with [JTAG adapter](https://www.adafruit.com/product/2094) and [cable](https://www.adafruit.com/product/1675).
      - Full-scale J-Link for commercial use (e.g., [J-Link BASE Compact](https://mou.sr/4oQkAls)).
      - ⚠️ The wiring show in the figure above is for the full-scale J-Link pinout. If you use the [JTAG adapter](https://www.adafruit.com/product/2094) the wiring may be different so make sure it is correct in your case!.

11. **Build and Flash**
   - Click on `Generate and Build` and wait for the application to build (this will take some time)
   - Rebuild existing configurations to generate the per-core `merged_openearable_v2_nrf5340_cpuapp.hex` and `merged_openearable_v2_nrf5340_cpunet.hex` files used by the flash scripts. Both scripts also accept the previous `merged.hex` / `merged_CPUNET.hex` layout.
   - Make sure your device is charged or powered via USB. If the battery is fully discharged, the charging management IC will no longer supply power to the MCU from the battery, so you won’t be able to flash the MCU unless the battery is charged or the device is directly powered via USB.
   - Open a new terminal in VS Code and run the following command from the root of the `open-earable-v2` directory to flash the FOTA build. Make sure to set the serial number of your J-Link (right click your J-Link in the `CONNECTED DEVICES` tab of the nRF connect extension and copy the serial number).
   ```bash
   # --right for the right ear device, or no flag to retain left/right bonding, --standalone for no pair   
   # --hw version is optional and can only be used with --left or --right
   ./tools/flash/flash_fota.sh --snr 123456789 --left --hw 2.0.1    
   ```
   - After flashing, the script resets the complete device and starts the application automatically. A reset failure stops the script and returns an error.

   - or without FOTA
   ```bash
   # --right for the right ear device, or no flag to retain left/right bonding, --standalone for no pair
   # --hw version is optional and can only be used with --left or --right

   ./tools/flash/flash.sh --snr 123456789 --left    
   ```
     
   - The FOTA update script is also available for Windows as `./tools/flash/flash_fota.ps1`. To execute it, open PowerShell with administrative privileges.

11. **Recover Board**
   - If the application or network core becomes unresponsive, or you encounter flashing issues, you can recover the board using the recovery script. The `--snr` parameter specifies the serial number of your J-Link debugger.
   - Ensure the device is powered via USB or that the battery is sufficiently charged before running the recovery process. Otherwise, the MCU may not power up correctly and the recovery will fail.
   ```bash
   ./tools/flash/recover.sh --snr 123456789
   ```
   - After successful recovery, you can attempt to flash the firmware again.
   
12. **Enable Debug Output**
   - Open the **J-Link Configuration** program on your computer.  
      - On macOS: Press `CMD` + `Space` and search for `J-Link Config`.  
      - On Windows: Search for the program from the taskbar.  
   - Ensure your J-Link is connected to your computer.  
   - In the **Connected via USB** table, locate your J-Link device. Double-click it or right-click and select **Configure**.  
   - Find the **Virtual COM-Port** option and select **Enable**. Click **OK** to apply the setting.  
   - Open **Visual Studio Code**.  
   - In the left sidebar, open the **Extensions** menu.  
      - Search for and install the [**Serial Monitor**](https://marketplace.visualstudio.com/items?itemName=ms-vscode.vscode-serial-monitor) extension.  
      - In the top menu bar, click **Terminal → New Terminal**.  
      - A terminal window will appear at the bottom of VS Code. Open the **Serial Monitor** tab.  
      - In the **Port** dropdown menu, select your J-Link’s COM port.  
      - Set the **Baud rate** to **115200**.  
      - Click **Start Monitoring**.  
      - Ensure your earable is connected to the debugger probe. You should now see debug output appearing when you interact with the device (e.g., press button).

13. **Recover Board**
   - If the application or network core becomes unresponsive, or you encounter flashing issues, you can recover the board using the recovery script. The `--snr` parameter specifies the serial number of your J-Link debugger.
   - Ensure the device is powered via USB or that the battery is sufficiently charged before running the recovery process. Otherwise, the MCU may not power up correctly and the recovery will fail.
      ```bash
      ./tools/flash/recover.sh --snr 123456789
      ```
   - After successful recovery, you can attempt to flash the firmware again (you will have to restore left/right bonding and hardware version).



## Main-board communication test

The [test script](tools/test/test_earable.sh) runs on an unprogrammed OpenEarable 2 main board. Power the board through USB, connect the J-Link to its SWD pads, including GND and VTref, and insert a known-good microSD card. SWD access to the nRF5340 application core must be available.

Install Python 3.9 or later and the SEGGER J-Link Software and Documentation Pack. Set up the Python environment once from the repository root.

```sh
python3 -m venv tools/test/.venv
tools/test/.venv/bin/python -m pip install -r tools/test/requirements.txt
```

Run the test from the repository root. The script selects the probe automatically when exactly one is attached.

```sh
./tools/test/test_earable.sh --list-probes
./tools/test/test_earable.sh --snr 123456789
```

| Component | Communication check |
| --- | --- |
| ADAU1860 DAC | Read the vendor and device ID over I²C. |
| MX25R6435F flash | Read the JEDEC ID and verify two SPI reads match. |
| BMX160 IMU | Read the chip ID and eight fresh accelerometer and gyroscope XYZ samples over I²C. Both sensors must produce varying, nonzero data. |
| BMM150 magnetometer | Read the chip ID and trigger eight magnetic field measurements through the BMX160. Check for varying, nonzero XYZ data and reject overflow. |
| BQ25120A charger | Read control registers over I²C and report USB power-good. |
| microSD | Read the card ID and capacity, then read block 0 with CRC verification over SPI. |
| KTD2026 LED driver | Read the three LED current registers over I²C. |
| Main-board microphone | Capture PCM via the ADAU1860 and check for varying samples. The speaker output stays muted. |

The script reports `✅ PASS` or `❌ FAIL` for each check and exits with a nonzero status if any check or target restoration fails. It drives the buses through SWD with the application core halted, temporarily enables the peripheral power rails, restores the charger, codec, and IMU settings, and resets the target. The test requires no bootloader or firmware and performs no programming or erase operations on internal flash, external flash, or the SD card.

## Contributing
Contributor workflow, validation steps, code documentation expectations, and repository-specific Git guidance are defined in [CONTRIBUTING.md](CONTRIBUTING.md).

If you change build behavior, flashing scripts, repository structure, or public firmware APIs, update that guide in the same change so the contributor documentation stays aligned with the repository.

## Hardware detection and battery profiles

Firmware 2.3.6 probes the IMU to select a battery profile even on a
charging-only boot. A valid legacy IMU at `0x68`
selects the VARTA CP1454 A4X profile. The standalone BMI160 at `0x69` selects
the Grepow GRP1454M1 profile for hardware 2.1.0. A failed probe or unexpected
address selects a 4.2 V fallback; the stored UICR revision cannot enable 4.3 V.

| Detected setup | Charge voltage | Gauge design capacity |
| --- | --- | --- |
| Legacy IMU, `0x68` | 4.30 V | 108 mAh |
| Standalone BMI160, `0x69` | 4.20 V | 111 mAh |
| Identification failed | 4.20 V | 108 mAh |

The VARTA, Grepow and fallback profiles request 100, 90 and 80 mA respectively.
All three use a 0–45 °C charging range and halve the current below 15 °C.
Grepow also halves the current above 40 °C. The BQ25120A rounds a 45 mA
request down to 40 mA. Once a temperature or gauge charge inhibit is active,
charger setup preserves it until both readings permit charging again.

**Deep-discharge recovery in 2.3.6**

USB precharge starts with valid measurements above 2.00 V if the gauge reads
below 3.00 V or the charger reports battery undervoltage (`BAT_UVLO`).
The application holds CD high at or below 2.00 V, during an invalid
measurement, or while the current settings are unconfirmed. It retries the
measurements and configuration on USB. If the first voltage at startup is
exactly 0 V, charging stays off until the gauge is ready and voltage is
read again. A second zero confirms the cutoff only after at least one
second. A positive voltage at or below 2.00 V or a zero after a nonzero
reading stops the USB session immediately. Both manufacturers prohibit
charging a cell that has previously fallen below 2.00 V. The firmware cannot detect the
cell's minimum voltage while unpowered. The pack must provide that protection.

| Profile | IPRETERM during recovery | ICHG during recovery | Normal IPRETERM |
| --- | --- | --- | --- |
| VARTA CP1454 A4X | 6 mA | 6 mA | 10 mA |
| Grepow GRP1454M1 | 6 mA | 6 mA | 10 mA |
| Unknown board | 4.5 mA | 5 mA | 10 mA |

The BQ25120A uses the same register for precharge and termination.
Both current settings are limited during recovery so that leaving hardware
UVLO cannot immediately start fast charging. With the
[charger's ±10% precharge tolerance](https://www.ti.com/lit/ds/symlink/bq25120a.pdf#page=9),
a 6 mA setting can deliver 5.4–6.6 mA. This fits
[VARTA's 0.01–0.07 C range](https://www.varta-ag.com/fileadmin/varta/industry/downloads/products/lithium-ion-cells/CoinPower_Handling_Precautions_and_Prohibitions.pdf#page=3).

The Grepow GRP1454M1 bare-cell specification (2025-11-13, section 10.3.3)
specifies 0.02–0.05 C, or at most 5.4 mA at the minimum capacity of 108 mAh.
The 6 mA precharge setting exceeds that limit. Unidentified boards retain
the lower limits shown in the table.

The first recovery attempt starts a 30-minute window. Normal charging resumes
after at least 15 minutes of enabled precharge once the cell measures at least 3.00 V, the charger
confirms `BAT_UVLO` has cleared and all other checks pass. The
[charger's 150 mV hysteresis](https://www.ti.com/lit/ds/symlink/bq25120a.pdf#page=33)
can keep hardware precharge active above 3.00 V. A failed fault-register
read delays normal charging and preserves any ongoing precharge.
Temperature holds, failed profile checks and missing readings pause the
15-minute minimum while the 30-minute window keeps running. The minimum
tracks software permission to charge. Measuring the actual current requires
hardware instrumentation. A timer interrupt blocks CD even if
the gauge is unavailable. The [IC safety timer](https://www.ti.com/lit/ds/symlink/bq25120a.pdf#page=25)
remains active and can stop precharge earlier (nominally 18 minutes with
the default three-hour fast-charge timer). A timeout produces a solid red
fault indication when the LED is available. When PG falls first, the application
rechecks VBUS until removal is confirmed or PG returns. A confirmed removal
clears the session. Before System OFF, a pending attempt gets up to 100 ms
for VBUS to fall after PG. If VBUS remains present, the guard stays set.
The PG interrupt holds CD high on insertion until a fresh
battery check. A CPU reset during recovery conservatively
stops that attempt while the retention register survives.

On USB, the periodic charger task also checks the programmed profile while
the chip reports charging. A mismatch requests a fresh setup. If the running
app sees SYSDWN before starting recovery, the charging-only boot starts the
attempt. An existing recovery can continue on USB without a SYSDWN reboot.
On battery power, SYSDWN still requests System OFF. The button or USB must
be available as a wake source before shutdown tears down the application.

**Verify on a bench before deployment.** Use a battery simulator to check
current, voltage measurement, CD timing and both timeout paths. The
[BQ27220 regulator input](https://www.ti.com/lit/ds/symlink/bq27220.pdf#page=6)
is specified from 2.45 V. Operation below that voltage requires hardware
validation. Confirm pack protection and the retry procedure with the cell
suppliers. Investigate failed recovery before reconnecting a pack.

The normal Grepow charge and discharge limits come from the GRP1454M1 1C pack design
guideline dated 2026-07-16. Its 111 mA discharge limit is separate from the
charger's 200 mA USB input limit; the gauge overload setting is not a physical
battery current limiter. The shared fuel-gauge CEDV coefficients have not been
characterized for the Grepow cell, so percentage/runtime accuracy still needs
discharge measurements. Existing Bosch IMU/magnetometer compensation and axis
mapping are retained; no new sensor calibration is required to enable this
hardware support.

Use `battery info` on the serial shell to inspect the detected profile, charger
voltage readback and gauge target. The selected profile remains fixed until
reboot, so a later sensor initialization cannot raise the fallback voltage.

With USB present, 2.3.6 MCUboot and the application hold CD high until
the application checks the battery and programs the selected current.
The application requests 4.20 V before probing the IMU. The bootloader
releases CD after I2C on battery power. FOTA retains the installed MCUboot.
Flash the bootloader over a wired connection to change its startup behavior.

The application tries to configure the 3.3 V rail up to three
times, 20 ms apart. If this fails, USB charging can proceed with the LED off.
The charging loop retries once per second while USB power is present. The LED
and SD card wait for successful rail configuration.

If the power-good interrupt is unavailable, the running application polls USB
once per second. A failed charger INT interrupt can still cause missed button
events. Each gauge configuration mode change has a five-second timeout.
After a setup failure, the battery worker waits for normal gauge operation
and checks voltage, temperature and charge inhibition before enabling CD.
Automatic setup can run again on the next boot. The full-charge-capacity
mismatch check can still reset learned capacity after a successful setup.

Charger setup clears retained CE and HZ_MODE bits and reads back the
programmed profile. A failed transfer or mismatched register inhibits
charging until the next successful setup. The charge task requests a new
check whenever needed. Only the battery worker or the initial battery
check can enable charging after validating the measurements.

Manual gauge setup
serializes the complete configuration against battery workers and diagnostic
reads; it cannot overlap a charging decision. IMU detection waits 10 ms for
sensor power-on reset after the rail has settled.

Auto-off defaults to disabled in every build. A power-saving mode previously
saved by the user remains in effect until changed through the power-saving
service.

## Battery States
Battery states will overwrite LED connection states. All LED states can be manually overwritten via BLE service.

On a fatal firmware error, the separate red error LED stays on and charging
is inhibited while battery supervision is unavailable. Release the button if
held, then press it to restart the Earable. Ordinary charger faults use the
status indications below and do not enter this button wait.

### Charging States

| LED State         | Description                                                                 |
|------------------|-----------------------------------------------------------------------------|
| 🟥 Red - Solid      | Charging inhibited or a charger fault is present*                       |
| 🔴 Red - Pulsing    | Pre-charge phase or system-down voltage not yet cleared                     |
| 🟧 Orange - Solid   | Power connected, but charging current is not verified or not at desired level |
| 🟠 Orange - Pulsing | At least 80% of the target charging current is reached                      |
| 🟢 Green - Pulsing  | Trickle charge; final voltage (constant voltage) reached. Can be disabled via config |
| 🟩 Green - Solid    | Fully charged                                                               |

*A persistent red LED needs diagnosis. The [charger safety timer](https://www.ti.com/lit/ds/symlink/bq25120a.pdf#page=25)
can stop charging if precharge takes too long. Avoid repeated reconnects to
clear a fault. Check the cell and charger before resuming use.


### Discharging States

| LED State           | Description                                                              |
|--------------------|--------------------------------------------------------------------------|
| 🟠 Orange - Blinking | Battery low (7% remaining or EDV2 reached). Disabled by default, enable via config |
| 🔴 Red - Blinking      | Battery critical (3% remaining or EDV1 reached)                          |


## Connection States
Battery states will overwrite LED connection states. All LED states can be manually overwritten via BLE service.

| LED State                           | Description                                                                 |
|-------------------------------------|-----------------------------------------------------------------------------|
| 🔵 Blue – Blinking Very Fast        | Configured as **left device**, searching for **right device**               |
| 🔴 Red – Blinking Very Fast         | Configured as **right device**, searching for **left device**               |
| 🔵 Blue – Blinking Fast             | Paired with left/right, **ready for device bonding**                        |
| 🔵 Blue – Blinking Slow             | Bonded, **waiting for connection**                                          |
| 🟢 Green – Blinking Slow            | **Connected**                                                               |
| 🟣 Purple – Blinking Slow           | **SD card recording**                                                       |

## SD Card
Because ZephyrOS does not allow remounting of SD cards, it is **very important that the device is turned of before inserting or removing the SD card**.
As long as a recording to the SD card is active, the LED light will blink purple.


### File Parsing
Files recorded to the local microSD card in the binary `*.oe` format can be parsed using <a href="https://colab.research.google.com/drive/1qwdvjAM5Y5pLbNW5t3r9f0ITpAuxBKeq" target="_blank">this Python notebook</a>.

## Citing
If you are using OpenEarable, please cite is as follows:
```
@article{roddiger2025openearable,
     title = {OpenEarable 2.0: Open-Source Earphone Platform for Physiological Ear Sensing},
     author = {Röddiger, Tobias and Küttner, Michael and Lepold, Philipp and King, Tobias and Moschina, Dennis and Bagge, Oliver and Paradiso, Joseph A. and Clarke, Christopher and Beigl, Michael},
     year = 2025,
     journal = {Proceedings of the ACM on Interactive, Mobile, Wearable and Ubiquitous Technologies},
     volume = {9},
     number = {1},
     pages = {1--33},
     publisher={ACM New York, NY, USA}
}
```



The BLE device-information firmware characteristic reports the release number
from `VERSION` (for example `2.3.3`). Development and Git suffixes remain in
internal build diagnostics.
