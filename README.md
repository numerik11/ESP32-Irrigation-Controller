![Platform](https://img.shields.io/badge/Platform-ESP32%20%7C%20ESP32--S3-blue)
![Zones](https://img.shields.io/badge/Zones-1%E2%80%9316-green)
![Web UI](https://img.shields.io/badge/Web%20UI-Local-orange)
![Weather](https://img.shields.io/badge/Weather-Aware-success)
![OTA](https://img.shields.io/badge/Updates-OTA-informational)
![MQTT](https://img.shields.io/badge/MQTT-Supported-purple)

# 🌱 ESP32 Irrigation: 1–16 Zone irrigation control

A flexible, locally controlled irrigation system for **1–16 solenoid valves**. It combines per-zone scheduling, optional weather-aware delays, optional tank/mains switching, sensor support, MQTT, and a responsive web dashboard.

Schedules run on the controller, so watering continues even when the internet is unavailable.

## 🚀 Install from your browser

👉 Connect the ESP32 by USB and open:

[![Install Firmware Online](https://img.shields.io/badge/⚡_Install_Firmware-2ea44f?style=for-the-badge)](https://numerik11.github.io/ESP32-Irrigation-Controller/web-flasher/) [![Android App](https://img.shields.io/badge/📱_Android_App-3ddc84?style=for-the-badge)](https://github.com/numerik11/ESP32-Irrigation-Controller/releases/tag/AndroidAPK)

## What can it do?

- Set watering days and up to **two start times per zone**.
- Start, stop or pause watering from your browser.
- Adjust watering for temperature and optional soil-moisture readings.
- Delay watering during rain, strong winds or selected no-watering times.
- Monitor an optional rainwater tank and switch between tank and mains water.
- Connect to **Home Assistant using MQTT**.
- Support optional displays and firmware updates over Wi-Fi.

Schedules run on the controller without internet once programed.

## Using the controller

### Dashboard

See which zones are running, what is scheduled next, current weather, tank reserve, the global runtime factor and any watering delays. Start or stop watering from here.

<img width="660" height="888" alt="image" src="https://github.com/user-attachments/assets/a87bdf6a-e1fb-4064-91c6-e1377ea2810d" />


### Setup

Change your watering schedules, outputs, weather rules and optional features.

<img width="643" height="856" alt="image" src="https://github.com/user-attachments/assets/22cd0e6e-08f0-4f2e-a308-5e88eb88a28f" />

### Events

Review each watering run in one row with its zone, start time, stop time and duration. Filter by zone, date or source, or hide manual runs. Download CSV retains the separate start and stop records.


<img width="669" height="728" alt="image" src="https://github.com/user-attachments/assets/3acb6984-e92b-474d-b4bf-27dc3f6e5f96" />

## Watering schedules

Open **Program Watering Times** on the Home page to set each zone's watering days and **two start times**, each with its own duration.


<img width="724" height="842" alt="image" src="https://github.com/user-attachments/assets/1452fc2e-2873-4793-807c-2ee0704f8f39" />


### Smart Watering

Enable **Smart Watering** in **Setup** to adjust scheduled and manual run times using weather and optional ground moisture. With it off, the programmed durations run unchanged by these rules.

**Temperature:** Choose the Temperature Basis: current temperature (with today's forecast maximum as a fallback), today's forecast maximum, or the midpoint of today's forecast minimum and maximum. Set the Cool, Hot and Very Hot thresholds and the percentage adjustment for each band. The Normal band has no temperature adjustment. If the selected temperature is unavailable, no temperature adjustment is applied. Temperature thresholds follow the Celsius or Fahrenheit unit selected in Setup.

**Rain:** Any measured rain in the last 24 hours up to the actual-rain skip threshold applies the configured Light Rain runtime adjustment (30% shorter by default). A run is skipped when actual rainfall or the next 24-hour forecast is *above* its configured skip threshold. The forecast does not otherwise shorten the duration.

**Ground moisture:** Enable the moisture input and choose a physical probe or Open-Meteo surface soil moisture. Open-Meteo's raw volume and calculated wetness are both shown in Setup.

**Moisture runtime adjustment:** Dry Soil Extra Runtime adds up to 30% by default at 0% wet and fades to zero by 25% wet. The bonus can be set from 0% to 100%. Wetter soil progressively shortens the weather-adjusted runtime; with the default 60% wet skip level, 50% wet keeps about half the runtime, and 60% wet or higher skips the run. This skip level starts at about 26% Open-Meteo water volume, preserving the previous trigger point. An unavailable reading leaves runtime unchanged. Dry and hot increases combine, but the final duration cannot exceed twice the programmed time.

For example, a 10-minute run with the default 20% Hot increase and 5% wet soil runs for about 14 minutes 53 seconds when rain rules do not apply. The same reading previously reached the 20-minute cap with a 100% dry-soil bonus; version 3.3.5 reduces the default bonus to 30%.

**Zone adjustments:** Each zone can use the global temperature percentages, opt out of runtime adjustments, or set custom Cool, Hot and Very Hot percentages. The rain and wet-soil skip limits still protect zones that opt out. **Minimum Adjusted Runtime** prevents shortening below the selected number of minutes, without lengthening a shorter programmed run. Set it to **0** to allow the full reduction. A skipped run stays skipped regardless of the minimum.

**Run Time 2 temperature rule:** if enabled set threshold to allow the second scheduled start only when the selected Temperature Basis is *above* it. An unavailable temperature skips that second start. When it runs, Run Time 2 uses its saved duration (no smart watering time added); rain rules still apply. The rule applies to every zone with Start 2 enabled. The first scheduled start and manual watering are unaffected. Turning Smart Watering off also disables this temperature rule.

### Weather delays

Enter your latitude and longitude to enable online weather information. You can configure delays for rain, recent rainfall, after-rain cooldown and strong winds.

Check the **Dashboard** or **Events** to see why watering has been delayed.

### No-watering periods

Under **Setup → No-Watering Periods**, add up to three times when automatic watering is blocked.

For example, block watering on weekends from **11:00 am to 5:00 pm**. Overnight periods are also supported.

Automatic watering stops during these periods, and affected runs are cancelled. Manual watering remains available.

## Optional tank and mains control

Connect a compatible tank-level sensor to monitor your water supply. With the required valve outputs, the controller can select tank or mains water automatically, or let you choose manually.

Use the **tank calibration page** to set the sensor’s empty and full readings.

## Getting started

### 1. Install the firmware

Connect your board to your computer by USB and open the **[Web Flasher](https://numerik11.github.io/ESP32-Irrigation-Controller/web-flasher/)**.

Choose the firmware for your board and follow the instructions. No Arduino IDE is needed.

### 2. Connect to your Wi-Fi

1. Join the **ESPIrrigationAP** Wi-Fi network from your phone or computer.
2. If it says “no internet”, choose to stay connected.
3. Open **http://192.168.4.1**.
4. Select your home Wi-Fi and enter its password.
5. Once setup finishes, reconnect your phone or computer to your home Wi-Fi.

The address `192.168.4.1` is only used during setup.

### 3. Open the controller

Use the **[Android app](https://github.com/numerik11/ESP32-Irrigation-Controller/releases/tag/AndroidAPK)** or open **http://espirrigation.local** while connected to the same network.

If that address does not work, use the controller’s IP address from the app or your router’s connected-device list.

### 4. Set up your zones

Open **Setup** and enter:

- Your zone names, output pins and relay polarity.
- Your timezone and correct local time.
- Watering days, start times and durations.
- Any optional weather, sensor, tank or display settings.

**Save your settings and manually test each valve before enabling automatic watering.**

## Hardware and wiring

Choose firmware that matches your hardware. Options include:

| Hardware | Use |
| --- | --- |
| ESP32 / ESP32-S3 | Standard controller |
| ESP32 with TFT or OLED | Controller with a local display |
| KC868-A6 / A8 | Controller with built-in relays |
| ESP8266 with I²C LCD | Separate lightweight firmware |

You will also need suitable relays, irrigation valves, a valve-rated power supply, wiring and a protective enclosure.

### Wiring example

Check all connections against your board and components before applying power.

![ESP32 irrigation controller wiring diagram](https://github.com/user-attachments/assets/df3b2d56-5021-43df-a429-55fd85ebc625)

### ESP32-S3 with six relays and 24 V AC valves

![ESP32-S3 six-zone wiring example](https://github.com/user-attachments/assets/f9d2c234-1e8a-4ff2-8e8d-51a5bdf73905)

### Optional TFT display

![TFT controller status display](https://github.com/user-attachments/assets/42fbe90b-aeb4-48c1-9cfa-cd5753487815)

### Wiring essentials

- Match the power supply’s voltage and AC/DC type to your valves.
- Never apply more than **3.3 V** to an ESP32 GPIO.
- Set relay polarity to match your module: **active HIGH** or **active LOW**.
- Use suitable surge protection: a flyback diode for DC valves or a rated MOV/RC snubber for AC valves. Never place a flyback diode across an AC valve.
- Keep valve wiring separate from sensor wiring.
- Protect mains connections and use a qualified person where required.

## Home Assistant

Enable **MQTT** in Setup and enter your broker details. The controller supports Home Assistant discovery for zone switches and selected status sensors.

To display today’s planned watering in a Home Assistant Webpage card:

```yaml
type: iframe
url: http://espirrigation.local/schedule-html
aspect_ratio: 60%
```

You can also open that address directly in your browser. Replace the hostname with the controller’s IP address if needed.

The schedule shows estimated watering times. Weather delays and pauses can change what actually runs. Check **Events** for watering history.

## Updating the firmware

For installations with browser update support:

1. Open **Setup → Firmware Updates** and set an OTA password of **8–64 characters**.
2. Open `http://<controller-ip>/update`.
3. Sign in with username **admin** and your OTA password.
4. Under **Install from GitHub**, check the board and choose **Download and install**. If watering is active, confirm whether to stop it.
5. Keep the page open and the controller powered until the browser verifies the restart. Updating clears queued runs.

For a local file, choose **Review file**, then **Install and restart**. Older versions may require a file upload or a GitHub link.

Use an application binary, not a merged full-flash image.

Older installations may need a USB update first to enable Wi-Fi updates. **Back up your configuration and schedules before erasing, as erasing removes saved settings.**

## Building with Arduino IDE

If you prefer to compile the firmware yourself:

1. Install **ESP32 by Espressif Systems** in Boards Manager.
2. Open the [ESP32 sketch](firmware/ESP32-Irrigation/ESP32-Irrigation.ino).
3. Select **ESP32 Dev Module** or **ESP32S3 Dev Module** for your board.
4. Choose **Minimal SPIFFS (Large APPS with OTA)** to support Wi-Fi updates.
5. Install the libraries required by your hardware, then compile and upload.

KC868 builds also require the [Kincony PCF8574 library](https://www.kincony.com/forum/attachment.php?aid=1697).

The [ESP8266 firmware](firmware/ESP8266-Irrigation/ESP8266-Irrigation.ino) is a separate version and uses different board settings.

## Troubleshooting

For development checks, run `npm --prefix tests test` from the repository root.
With Arduino CLI and the required board cores and libraries installed, run
`.\tests\verify-ota.ps1 -Target all` to compile both ESP32 targets with OTA support.

| Problem | What to check |
| --- | --- |
| Dashboard will not open | Connect to the same Wi-Fi and try the controller’s IP address. |
| Scheduled watering does not start | Check local time, watering days, master control, pause and weather delays. |
| Wrong valve turns on | Check output pin assignments and relay polarity. |
| Smart Watering does not shorten a run | Check **Minimum Adjusted Runtime**. |
| Browser update page is unavailable | Your installation may need a USB update first. |

## Help and feedback

Visit the [GitHub project](https://github.com/numerik11/ESP32-Irrigation-Controller) to report a bug or suggest an improvement.

If you find the controller useful, consider giving the project a star.

Beau
