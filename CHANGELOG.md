# Changelog

## 1.1.0, 2026-12-28

- Only complete messages are used: the length, end byte and checksum must all be right. Damaged ones are ignored and logged as "Ignored damaged message".
- A status message must be long enough to hold the values read from it, so bytes left over from an earlier message are never used.
- Reading no longer blocks. A leftover byte used to hold up the controller until more traffic arrived.
- Messages of up to 40 bytes are accepted. The January attempt (3fbeb09, reverted) refused anything over 20, which included the 21-byte status message.
- Commands sent to the heat pump are unchanged.
- Validated on a PC with 513 captured messages and 60,000 simulated ones, most of them damaged. Compiles for the ESP8266 with ESPHome 2026.12.2. Installed on the controller on 2026-12-28 (ESPHome 2026.12.2): in the first 75 s of log watched, every reading requested was answered and no message was rejected. Switching from Home Assistant not yet tried on it.
