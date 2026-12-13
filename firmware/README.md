# Cobra Box firmware (ESP32-S3)

PlatformIO project. Build and flash from this folder through the board's UART USB-C port:

    python -m platformio run -t upload --upload-port COM6

Change the Bluetooth pairing passkey from the phone page after the first pairing (the default is in box.h).
