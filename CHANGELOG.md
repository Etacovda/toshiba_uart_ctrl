# Changelog

## 1.4.0, 2026-12-28

- The controller now registers with the pump as the second wall controller (address 0x61) and checks in every 30 s, using the messages a real one was captured sending. Until now it used the main controller's address, 0x60. If the pump does not accept it within 90 s it goes back to 0x60. To turn this off, set `second_controller: false` under `ToshibaUART`.
- It waits for a gap before sending, so it no longer talks over the wall controller or the pump.
- Only replies addressed to this controller are taken as replies to it.
- Installed on the controller on 2026-12-28 at 02:56. In the first 3.5 minutes, with the heat pump off: registered (readings answered to 0x61, no fall-back), no fault, no damaged messages. Switching not yet tried on it.

## 1.3.1, 2026-12-28

- Fixes fault E09 (two main wall controllers) caused by 1.2.0 and 1.3.0. They sent `E0:61:31` to confirm changes and `E0:61:29` to ask for the fault code. Only the main wall controller sends `E0:61` messages, so it reported a second one. The fault cycled the water pump, which was another change to confirm, so it repeated. Neither message is sent any more.
- An unexpected change to a switch is shown when the next status message agrees, within 30 s. A change asked for from Home Assistant needs only one message. Temperatures and what is running are shown straight away.
- `fault` starts as None and follows the pump's announcements.

## 1.3.0, 2026-12-28

Fixed
- Switching Zone 1 off no longer switches hot water off. The old command (0x0A) did both; the wall controller sends 0x02.
- Zone 1 water temperature: read from the byte this unit uses, so it no longer shows -16.
- A target set while Zone 1 or hot water is off is now sent when it is switched on. A cooling target is never sent to heating, or the other way round. A target the pump refuses is retried 5 times and then the real one is shown; before, it was repeated for ever.
- Cooling targets now use the same bytes as the wall controller.
- Inlet, outlet, cylinder, discharge and suction temperature and low pressure: the pump's answers were being thrown away.
- Counters: 0x74 was missing from the request list, so each counter showed the next one's value ("heating compressor uptime" was really the built-in pump's). They are now in hours, not seconds.
- Outdoor unit current shows tenths of an amp. Half-degree targets are kept.

New
- Text sensor `fault`: the pump's fault code, such as E03, or None. Also shown in `status`.
- Switches `silent_mode`, `hotwater_boost`, `antibacteria`, `frost_protection`, `night_setback`. Nothing is sent until one is pressed.
- Binary sensors `water_pump`, `external_booster`. Sensor `damaged_messages`.
- All 27 values the pump can be asked for now work, with units. A value the pump says it does not have is not asked for again until a restart.

Installed on the controller on 2026-12-28. The pump answers 25 of the 27 values (not 0x03 wall controller temperature or 0x7A high pressure) and reports no fault. One damaged message was caught within 4 minutes: `F0 F0 0C 70 60 E0 C0 5C 00 2B C3 A0`, where `80` had arrived as `C0`. Pressing the switches not yet tried.

The feature commands, status bits and fault codes are as documented for this generation by [esphome-toshiba-ab](https://github.com/makusets/esphome-toshiba-ab).

## 1.2.0, 2026-12-28

- A changed state (switches, what is running, targets) is shown only once a second message in a row agrees. A state the next message contradicts is ignored and logged as "Ignored a state the pump did not confirm".
- After a switch is pressed (Zone 1, hot water, auto, cooling), it keeps showing what was asked for until the pump confirms. Messages still giving the old state do not turn it back. The command is repeated every 5 s, up to 5 times, and then the switch returns to the pump's real state.
- Zone 1 is not started while a cooling/heating mode change is waiting for confirmation, and not at all if that change fails.
- A second switch command sent straight after another is no longer dropped. Cooling pressed twice within 5 s is sent late instead of ignored.
- To avoid waiting up to 30 s for that second message, the controller asks for one, using the wall controller's own status request. It asks up to three times, then waits for the wall controller's next request.
- New text sensor `status`: Cooling, Heating, Heating (backup element), Heating hot water, Heating hot water (element), Idle (cooling on), Idle (heating on), Idle (hot water on), Off, Starting, Not responding.

- Validated on a PC (10 test runs) and compiled for the ESP8266 with ESPHome 2026.12.2.
- Installed on the controller on 2026-12-28; readings correct in the first minute. Pressing the switches on it not yet tried.

## 1.1.0, 2026-12-28

- Only complete messages are used: the length, end byte and checksum must all be right. Damaged ones are ignored and logged as "Ignored damaged message".
- A status message must be long enough to hold the values read from it, so bytes left over from an earlier message are never used.
- Reading no longer blocks. A leftover byte used to hold up the controller until more traffic arrived.
- Messages of up to 40 bytes are accepted. The January attempt (3fbeb09, reverted) refused anything over 20, which included the 21-byte status message.
- Commands sent to the heat pump are unchanged.
- Validated on a PC with 513 captured messages and 60,000 simulated ones, most of them damaged. Compiles for the ESP8266 with ESPHome 2026.12.2. Installed on the controller on 2026-12-28 (ESPHome 2026.12.2): in the first 75 s of log watched, every reading requested was answered and no message was rejected. Switching from Home Assistant not yet tried on it.
