# DAPScope on STM32H723

`dap_scope` sends self-describing float samples through RTT up-channel 1. Up-channel 0 remains the framework log channel; the existing J-Scope module retains channel 2.

The H723 link script places `.bss` in D1 SRAM at `0x24000000` with a size of `128 KB`. The RTT control block and DAPScope buffer are statically allocated there, so the host can scan that range directly. The host target name is `stm32h723xx`.

```c
#include "dap_scope.h"

SCOPE_PLOT(gyro_x, gyro_y, gyro_z, accel_x, accel_y, accel_z);
```

The INS task emits the BMI088 gyro and accelerometer X/Y/Z values at 1 kHz. The IMU must initialize successfully before samples are available. The RTT channel has one sample schema, so chassis PID values are not sent on this channel.

The board clock is derived from its 24 MHz HSE. `BSPInit()` passes CMSIS `SystemCoreClock` to `DWT_Init()`, which supplies the microsecond timestamps. The current clock tree runs the H723 core at 240 MHz; this avoids reusing the F407 clock value from the original integration.

Install the host dependencies, then connect without resetting the running target:

```powershell
python -m daplink_jscope -t stm32h723xx --search-range 0x24000000,0x20000
```

The `--search-range` option can be repeated to include additional RAM regions. It should match the RAM used by the active link script.

## Desktop control

Launch the desktop DAPScope Studio shortcut. The shared probe service starts automatically when needed. Output frequency is adjustable from 1 to 1000 Hz while connected; IMU acquisition and the INS task continue at 1 kHz.

StartINSTASK calls dap_scope_should_sample() every task cycle and sends values only when requested by the output phase accumulator. RTT down-channel 1 (DAPScopeCtl, 64 bytes) accepts two little-endian words: 0x31524353 and frequency in Hz. RTT up-channel 1 remains the data channel. Metadata is repeated at the next sample after 250 ms, so attaching also works at low output rates.

Desktop source and usage guide: D:/Main_FIles/free-deng/daplink-jscope/docs/studio-user-guide.md.
