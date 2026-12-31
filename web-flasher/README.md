# ESP32 Irrigation Firmware Update

This folder contains a browser-based USB firmware installer for the ESP32 irrigation firmware.

Goto: https://numerik11.github.io/ESP32-Irrigation-Controller/web-flasher/

## Boards

- ESP32 Dev Module
- ESP32-S3 DevKitC-1 with 16 MB of flash (N16)

## Use

### ESP32-S3 first installation and recovery

The 16 MB S3 USB package uses a DIO bootloader. On the tested 16 MB
board, this resolved the QIE warning and LittleFS format failure that stopped
startup before the Wi-Fi portal. Check the flash capacity before installing.
The 16 MB image is incompatible with 4 MB and 8 MB boards.

For this bootloader fix, use the USB installer even if the version check says
"Up to date". Browser OTA only replaces the application. A full erase clears
saved settings and schedules. On first boot with no saved Wi-Fi, connect to
`ESPIrrigationAP` and open http://192.168.4.1/.

### Version 3.3.8

Events shows each watering run once, with the zone, start, stop, duration and source. New runs use the controller timer, including runs stopped early. Older runs use the time between matching records. Missing times are marked unknown or incomplete.

Download CSV still exports separate start and stop records. New stop records append a run reference, elapsed seconds and manual flag to the final field.

### Version 3.3.7

- Home keeps individual zone controls. To stop all watering and clear queued runs, open **Events** and select **Stop All**.
- **Current Configuration** links to five settings and shows whether Smart Watering is enabled. Open **Smart Watering & Delays** to change it. Forecast site and model remain in the forecast settings.
- On boards with a configured RGB status LED, a slow green blink means idle. Blue pulses indicate active watering, including manual runs. Red pulses indicate a rain or wind delay, a cooldown, a pause or a disabled master switch.

### Version 3.3.6: saved Run Time 2 and Home runtime factor

When the Run Time 2 temperature rule permits a second scheduled run, it uses
the saved Run Time 2 exactly. Rain and wet-soil skip rules still apply. The Home
page now shows the live Global Runtime Factor beside Tank Reserve.

### Version 3.3.5: calibrated moisture and gentler dry-soil boost

Open-Meteo 0-1 cm water volume is converted to wetness using the points
8% volume = 5% wet, 18% = 25%, 23% = 50%, and 36% = 100%. The default
wet-soil skip level becomes 60% wet, keeping the former trigger at about
26% volume. Dry soil can add runtime, with the default bonus reduced to 30%
after 100% proved too strong at low moisture. The bonus and hot adjustments
combine, with the final runtime capped at twice the programmed duration.

### Version 3.3.4: Run Time 2 temperature rule

Smart Watering can now skip the second scheduled run unless the selected
temperature is above a set threshold. The first scheduled run and manual
watering are unchanged. The Home schedule editor is named Program Watering
Times.

The first v3.3.4 ESP32 Dev Module USB package accidentally contained an ESP32-S3
bootloader and could show `wrong chip id 0x0009` in the serial monitor. Refresh
the web flasher page and reinstall the ESP32 Dev Module image to recover. The
corrected package retains firmware version 3.3.4.

### Version 3.3.3 build: Setup section Save buttons

Each Setup section now has a Save Changes button at the bottom. The Home page
no longer shows the four redundant section headings, and Setup uses Timezone in
place of Time. This keeps version 3.3.3; reinstall it to get these changes if
you already installed an older 3.3.3 build.

### Version 3.3.3: ST7789 color correction

The self-healing redraw now restores the ST7789's inversion-on setting used by
the display library, so normal colors return after each full-screen refresh.

### Version 3.3.2: TFT refresh recovery

Introduced inversion and rotation register refresh before each full-screen TFT
redraw. Version 3.3.3 corrects the ST7789 inversion setting used here.

### Version 3.3.1: Smart Watering and page layout

Smart Watering now combines temperature, actual rainfall from the previous 24
hours, and a valid selected ground-moisture reading. Rain reduces the runtime
factor by 25% at 1 mm, 50% at 3 mm, and 75% at 5 mm. A moisture reading of
36% wet keeps 64% of the temperature-and-rain factor; the configured rain and
wet-soil skip limits still take priority. Home shows rain and the resulting
global factor. Setup uses the renamed sections and equal-sized action buttons.
The Home and Setup shortcut strips have been removed.

### Version 3.3.0: independent source relay disabling

Setting City Water Relay GPIO to **-1** disables the mains source output and
frees onboard relay 5 for zone 5. Setting Tank Relay GPIO to **-1** disables
the tank source output and frees onboard relay 6 for zone 6. Set the zone
count to **6** to use all six KC868-A6 relays as zones. Each source can be
disabled independently; an unused relay stays OFF. Source switching preserves
running zones 5 and 6. The **Enable Tank** option still controls water-source
selection: unchecked selects mains.

The zone 5/6 correction retains version **3.3.0**; reinstall it if you already
installed the earlier 3.3.0 build.

### Version 3.2.10: KC868-A6 I2C fix

I2C now starts after the saved pin settings load. Relay expanders use those same
pins, initialize their outputs OFF before starting, and report initialization
failure. OLED initialization preserves the configured bus.

For KC868-A6, choose **ESP32 Dev Module**. The ESP32 defaults are now SDA **4**
and SCL **15**. Existing saved settings are preserved: after updating, set these
values in Setup, save, and reboot. The onboard inputs and relays should appear
at **0x22** and **0x24**; the configured SSD1306 address is **0x3C**.

Use Chrome or Edge. ESP Web Tools needs Web Serial, so Firefox and Safari will not work.

When GitHub Pages is enabled for this repository, open:

```text
https://numerik11.github.io/ESP32-Irrigation-Controller/web-flasher/
```

If that URL returns `404`, GitHub Pages has not been enabled or has not finished deploying yet.

For local testing:

```powershell
cd web-flasher
python -m http.server 8080
```

Then open:

```text
http://localhost:8080
```

Choose the correct board, click Install, and select the ESP serial port when the browser asks.

## Browser OTA

Enter the controller's IP address or hostname and select **Open controller OTA**. Sign in as **admin** with the configured OTA password. Check the detected board under **Install from GitHub**, then select **Download and install**. Keep the tab open until the restart is verified. Updating stops watering and clears queued runs.

Older installations may need the **Copy** button for the GitHub link or the matching application file. The 3.3.6 build with one-click installation shares its version number with earlier builds. If you still see a URL field, use it to install this build.

The online updater does not start an OTA installation automatically. The browser must be able to reach the controller's address.

## Refresh Binaries

After rebuilding firmware, copy the generated files from `.pio/build/<env>/` into the matching board folder:

- `bootloader.bin`
- `partitions.bin`
- `firmware.bin`

The S3 package uses `default_16MB.csv`, with two 0x640000-byte application slots
and LittleFS at 0xC90000. Build the S3 bootloader and application together
with DIO flash mode, `dio_qspi` memory type, 16 MB flash, an 80 MHz flash clock,
an 80 MHz CPU, `ARDUINO_USB_CDC_ON_BOOT=0` and `ENABLE_OTA=1`. Serial logs
use the USB-to-UART port at 115200 baud. Changing only the image header can
leave a bootloader that attempts to enable QIO.

Also include `boot_app0.bin` from:

```text
%USERPROFILE%\.platformio\packages\framework-arduinoespressif32\tools\partitions\boot_app0.bin
```

Set both manifest `version` values and `updaterVersion` in `index.html` to the firmware version. Update `updaterBuild` and each manifest part's `?v=` token whenever publishing new binaries so browsers fetch the refreshed files.
