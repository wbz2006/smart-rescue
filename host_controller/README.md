# Rescue Keyboard Controller

`RescueKeyboardControllerSmoothStop.exe` controls the rescue car through the USART7 RX pin.
The program opens the selected COM port at `921600 8N1`, sends the existing Seasky
`0x0202` control frame at 100 Hz, and shows text received from USART7 TX.

WASD maps to forward, reverse, left turn, and right turn. Holding more than one key
creates a combined linear/angular command. Releasing all keys sends a zero-speed
`CHASSIS_MOVE` frame so the motor speed loop can decelerate without a stop-state jump.
The application clears pressed keys when it loses focus. Disconnecting or closing sends
`CHASSIS_ZERO_FORCE` as the final safety command.

The current smooth-stop build is `dist/RescueKeyboardControllerSmoothStop.exe`.

Connect the USB-to-serial adapter as follows:

- Adapter RX <- board USART7 TX (PE8), for debug text.
- Adapter TX -> board USART7 RX (PE7), for control frames.
- Adapter GND <-> board GND.

USART10 remains the original 115200 control/telemetry port. A valid USART7 control
frame has priority over USART10; after 200 ms without a valid USART7 frame, firmware
falls back to a valid USART10 control frame.

To rebuild the executable on Windows:

```powershell
Set-Location host_controller
./build.ps1
```
