# PlatformIO: Flashing the EKG project

Short steps to build and upload `EKG_1.1.ino` using PlatformIO (VS Code):

- **Install**: Install the `PlatformIO IDE` extension in VS Code.
- **Open project**: Open the folder containing `EKG_1.1.ino` (this project root).
- **Build**: Use PlatformIO toolbar or run in PowerShell from the project folder:
```powershell
pio update
pio run -e esp32s3
```
- **Upload**: Connect your ESP32 (M5 Atom S3) via a data-capable USB cable, find the COM port in Device Manager (e.g., `COM3`), then upload:
```powershell
# Replace COM3 with your actual port
pio run -e esp32s3 -t upload -v -p COM3
```
- **Monitor serial**:
```powershell
pio device monitor -p COM3 -b 115200
```

Notes & troubleshooting:
- If the device does not appear in Device Manager, try a different cable/USB port and install drivers for `CP210x` or `CH340` if your board uses those chips.
- If upload fails with connection errors, try holding the `BOOT` button (if present) while starting the upload, or press `EN/RESET` immediately after upload begins.
- Adjust `board` in `platformio.ini` if you have a more specific board ID for the M5 Atom S3 (PlatformIO's `esp32-s3-devkitc-1` works for most S3 dev modules).

If you want, tell me the COM port (e.g., `COM3`) and I can run the upload and serial monitor commands for you from PowerShell.