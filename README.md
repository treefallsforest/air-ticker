# Air Ticker

> **Status: Work in Progress** — Firmware compiles cleanly for ESP32-C5; live hardware testing is still pending.

A passive dual-band (2.4 GHz & 5 GHz) Wi-Fi Probe Request scanner and motion-activated LED matrix ticker built for the **ESP32-C5**.

## Background: Why Devices Broadcast Their Wi-Fi History

Whenever a smartphone, laptop, or tablet has Wi-Fi turned on and isn't currently connected to a network, it actively searches for familiar networks to reconnect quickly. To do this, many devices periodically broadcast small unencrypted management packets called **Wi-Fi Probe Requests** into the surrounding air—effectively calling out the names (SSIDs) of networks they remember (*"Is `Home_WiFi` nearby? Is `Office_5G` here? What about `Hotel_Guest`?"*).

From a **security and privacy** perspective, this everyday behavior is surprisingly revealing:

- **Invisible digital trail:** Even when a phone is locked in a pocket, its Wi-Fi radio can broadcast a list of previously visited locations—homes, workplaces, cafés, hotels, and transit hubs—to anyone within radio range.
- **No connection required:** These probes are sent in the clear before any network connection is established, meaning passive listeners can receive them without interacting with the device at all.
- **Modern mitigations:** Newer operating systems increasingly randomize MAC addresses and prefer silent/wildcard probes, yet many devices, IoT gadgets, and hidden-network configurations still broadcast saved SSIDs openly.

**Air Ticker** is a minimalist privacy-awareness and ambient hardware project that makes this invisible radio chatter visible on a small LED ticker when someone walks by. By design, it **never records MAC addresses or device identifiers**—it only surfaces the network names themselves, turning a quiet privacy phenomenon into a tangible reminder of what our devices broadcast into the air.

## What It Does

Air Ticker listens passively to the surrounding Wi-Fi spectrum in promiscuous mode, hopping across both **2.4 GHz** (channels 1–13) and **5 GHz** (UNII channels 36–165) bands:

- **Client Probe Requests Only:** Captures only 802.11 Management **Probe Request** frames (subtype `0x04`) sent by client devices (phones, laptops, etc.) that contain a non-empty SSID. Access Point Beacon frames and wildcard/broadcast probes are ignored.
- **Minimal, Privacy-Conscious Storage:** Stores **only** two fields in internal LittleFS (`/ssids.csv`):
  1. Timestamp (uptime or NTP time if synchronized)
  2. Discovered SSID name
  *(No MAC addresses, RSSI, channels, or frequencies are recorded.)*
- **Fast O(1) Deduplication:** On boot, previously logged SSIDs are hashed (64-bit FNV-1a) into an in-memory `std::unordered_set<uint64_t>` (RAM/PSRAM). Incoming packets are parsed inside a lightweight, allocation-free Wi-Fi callback and pushed to a FreeRTOS queue so `loop()` handles deduplication, LittleFS appending, and display queuing without blocking packet capture.
- **Motion-Activated Live-First LED Ticker:**
  - The MAX7219 LED matrix stays completely off (shutdown mode) by default.
  - When the SR602 PIR presence/motion sensor detects activity (`HIGH`), the device wakes the display and immediately enters **live mode**.
  - **Live priority & newest-first order:** Newly discovered live SSIDs are always prioritized and shown first. Whenever no live discoveries are pending, the ticker falls back to unseen SSIDs from memory in **newest-to-oldest** order.
  - **1-hour freshness window:** Only unseen SSIDs discovered within the last **1 hour** are ever shown on the display. Older entries are kept permanently in LittleFS (`/ssids.csv`) and the deduplication table, but are never scrolled on screen.
  - Scrolls **only** the SSID names right-to-left (no timestamps, prefixes, or extra text). Once all eligible unseen SSIDs have been scrolled, they are marked as shown and the display powers back down. If there are no eligible unseen SSIDs, the display remains completely dark.
- **Serial Monitor Interface (115200 baud):**
  - Logs each newly discovered SSID with its timestamp.
  - `dump` — Prints the entire LittleFS database in CSV format (`timestamp,ssid`).
  - `clear` — Wipes the LittleFS database, in-memory hash table, packet queue, and unread display queue.

## Hardware

| Component | Details |
| :--- | :--- |
| **MCU Board** | Waveshare / generic **ESP32-C5** dev board (16 MB Flash, 8 MB PSRAM, Dual-band 2.4 GHz & 5 GHz Wi-Fi 6) |
| **Display** | 4× chained **MAX7219** 8×8 LED matrix modules (32×8 pixels total) |
| **Presence / Motion Sensor** | **PIR mini SR602** (3.3 V digital `OUT` pin) |
| **Storage** | ESP32-C5 internal Flash (`LittleFS`) |

### Default Pinout

All pins are configurable via `#define` constants at the top of [`src/main.cpp`](src/main.cpp):

| Peripheral | Signal | Default GPIO |
| :--- | :--- | :--- |
| **MAX7219** (SPI) | `DIN` (MOSI) | `GPIO 5` |
| **MAX7219** (SPI) | `CLK` (SCK) | `GPIO 6` |
| **MAX7219** (SPI) | `CS` (LOAD) | `GPIO 4` |
| **PIR SR602** | `OUT` | `GPIO 10` |

> **Note:** On ESP32-C5, avoid `GPIO 15–22` (internal Flash/PSRAM) and `GPIO 13–14` (native USB). If your MAX7219 text appears mirrored or rotated, adjust `MAX_HARDWARE_TYPE` in `src/main.cpp` (default: `MD_MAX72XX::FC16_HW`).

## Libraries & Dependencies

Managed automatically via [`platformio.ini`](platformio.ini) (or install manually in Arduino IDE):

- `majicdesigns/MD_Parola`
- `majicdesigns/MD_MAX72XX`
- Built-in ESP32 Arduino Core 3.x / 4.x (`LittleFS`, `SPI`, `esp_wifi`)

## Build & Upload (PlatformIO)

```bash
# Build firmware
pio run

# Flash to ESP32-C5
pio run --target upload

# Open Serial Monitor (115200 baud)
pio device monitor
```

## License

This project is licensed under the [MIT License](LICENSE).

## Legal Notice

This project is intended strictly for **educational, research, and privacy-awareness purposes**.

Air Ticker operates purely as a passive radio receiver for unencrypted 802.11 Probe Request SSID broadcasts—it does not connect to networks, inject or modify frames, perform active scanning, or record MAC addresses, payloads, or user traffic.

Before building or operating this device, **you are solely responsible for ensuring compliance with all applicable local, national, and regional laws and regulations**, including telecommunications, radio-monitoring, and data-protection/privacy laws (such as GDPR in the EU). The authors and contributors assume no liability for any misuse or unlawful operation of this software or hardware.
