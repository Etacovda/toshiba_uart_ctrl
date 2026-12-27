# Message tests

Version 1.3.0, 2026-12-28

`test_messages.cpp` runs the real `toshiba_uart.cpp` on a PC, using small stand-ins for ESPHome in `stubs/`. It replays the traffic in `components/ToshibaUART/logs_from_uart` as well as damaged, late and cut-off messages. With a C++20 compiler, from the repo root:

    c++ -std=c++20 -w -Itests/stubs -Icomponents/ToshibaUART tests/test_messages.cpp components/ToshibaUART/toshiba_uart.cpp -o test_messages
    for t in misread captured slow_loop damaged commands sensors switching mode_fails disagree text features targets second refused; do ./test_messages components/ToshibaUART/logs_from_uart $t || echo FAILED; done

`misread` is the fault that led to 1.1.0: the wall controller's 30-second status request arriving with its sender byte damaged (`60` as `70`). Before 1.1.0 it was read as a status message: Zone 1 off, auto on, 20 °C and hot water 64 °C.
