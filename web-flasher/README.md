# ESP32 Irrigation Firmware Update

This folder contains a browser-based USB firmware installer for the ESP32 irrigation firmware.

Goto: https://numerik11.github.io/ESP32-Irrigation-Controller/web-flasher/

## Boards

- ESP32 Dev Module
- ESP32-S3 DevKitC-1

## Use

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

Choose the matching board, then download the application .bin or copy its GitHub firmware URL. Enter the controller's IP address or hostname in the online updater and select **Open controller OTA** to open its /update page in a new tab. The default address is espirrigation.local. Sign in with the OTA password configured on the controller, then upload the file or install from the copied URL.

The online updater does not start an OTA installation automatically. The browser must be able to reach the controller's address.

## Refresh Binaries

After rebuilding firmware, copy the generated files from `.pio/build/<env>/` into the matching board folder:

- `bootloader.bin`
- `partitions.bin`
- `firmware.bin`

The published ESP32-S3 installer uses the 4 MB `min_spiffs.csv` OTA partition
layout and DIO flash mode. Build its image with those settings so the firmware,
bootloader, and partition table match the manifest.

Also include `boot_app0.bin` from:

```text
%USERPROFILE%\.platformio\packages\framework-arduinoespressif32\tools\partitions\boot_app0.bin
```

Set both manifest `version` values and `updaterVersion` in `index.html` to the firmware version. Update `updaterBuild` and each manifest part's `?v=` token whenever publishing new binaries so browsers fetch the refreshed files.
