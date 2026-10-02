# Software validation, 2026-10-02

The validation recorded here ran via SSH on **a remote Linux CUDA host**. No separate host service was started for this library. This repository was checked from `/tmp/refereelink-football-test`. A separate host program was also checked that day; its modules are not in this repository.

| Check | Observed result | Boundary |
| --- | --- | --- |
| Separate host telemetry checks | 15 passed, outside this repository | Frame parsing, a host 2D solve and rejection, freshness, bounded history, idle versus simulation, and that host's own lifecycle |
| Host serial reader through a Linux PTY | Included in those 15 | Separate UWB and IMU reader paths, fragmented reads, peer disconnect and stale latest values; no physical device |
| Strict C11 build | Passed with `-Wall -Wextra -Werror -pedantic` | Core parser, HAL adapter against explicit stub, application integration example, binary bridge |
| Core C assertion suite | Passed | Official raw IMU sample, signed little-endian units, bad checksum/boundaries/ranges/tags, two channels, queue overflow recovery and 200,000 deterministic noise bytes |
| HAL stub assertion suite | Passed | ISR deferral, receive rearm, unrelated UART, deferred abort/restart, partial-frame reset and retry flags |
| Bridge black-box Python tests | 4 passed | Byte-preserving output, diagnostics on stderr, invalid packets withheld, channel isolation |
| AddressSanitizer + UndefinedBehaviorSanitizer | Both core/HAL suites passed | No reported host memory/undefined-behavior findings in those exercised cases |

Command used on the remote host for this repository:

```sh
make -C /tmp/refereelink-football-test test PYTHON=/path/to/cuda-venv/bin/python
```

The separate host program's parser and service checks also passed that day (15 tests). Those modules are not part of this library, and this repository does not reproduce them.

For sanitizer checks, both C suites were compiled separately with `-std=c11 -g -O1 -fsanitize=address,undefined -fno-omit-frame-pointer` and executed successfully. The HAL suite defines `RF_HAL_HEADER="fake_hal.h"` and adds the test include directory; it **does not link or exercise real STM32 peripherals**.

The separate host's Python run emitted one environment warning: installed Starlette reported its `httpx` TestClient integration as deprecated. Those checks still passed. pySerial 3.5 was installed into that remote virtual environment for the host PTY reader checks. This library's `make test` does not use Starlette or pySerial.

Not validated: board model, pinout, STM32 cross-compilation/linking, actual interrupt or DMA timing, firmware flashing, physical wiring/voltage, vendor RF ranging/accuracy, sensor installation axes, live full-field football motion or simultaneous camera+hardware timing. The deliverable is this portable software layer. A host may read the preserved UART frames and solve position itself. Actual board integration remains pending hardware arrival.
