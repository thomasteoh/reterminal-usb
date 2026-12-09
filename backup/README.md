# Stock firmware backup

- `e1001-sensecraft-1.0.6-full.bin`: full 32 MB flash dump, SenseCraft HMI app 1.0.6, taken 2026-12-09.
- ESP32-S3 rev v0.2, flash W25Q256 (32 MB).
- Verified on-device in 1 MB chunks: 31/32 identical; the first 1 MB differed only in
  NVS sector 0x5f000 (1011 bytes), which the stock firmware rewrites on every boot.

Restore:

    python3 -m esptool --chip esp32s3 --port /dev/cu.usbserial-1110 --baud 460800 write_flash 0x0 e1001-sensecraft-1.0.6-full.bin

The .bin is not in git (it holds the stock firmware's NVS, including saved Wi-Fi credentials). Keep it somewhere safe.

Or use Seeed's web flasher (SenseCraft HMI, "Full Flash"):
https://seeed-projects.github.io/OSHW-reTerminal-Series-E-D/

Partitions: nvs 0x9000 (500K), otadata 0x86000, phy_init 0x88000,
app0 0x90000 (12M), app1 0xc90000 (12M), spiffs 0x1890000 (6M).
