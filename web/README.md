# ESP32 controller styles

Edit the page styles here and run `python web/build_styles.py` from the repository root. Commit the updated CSS and generated `firmware/ESP32-Irrigation/ui_styles.h` together. Keep that header beside the sketch when copying it into the Arduino IDE.

The controller serves each page's styles and shared rules as a compressed file with a content-specific URL. Browsers can reuse cached styles until the CSS changes. No separate filesystem upload is needed.

Run `npm --prefix tests test` to check the embedded styles, Setup polling and Smart Watering explanations. Run `python tests/test_scheduler.py` with a host C++ compiler for the scheduler and Stop All checks.
