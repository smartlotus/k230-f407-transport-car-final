# hw-ports brief: device drivers that also run on a PC, config-driven STM32 ports, bench probes

Repository `~/Desktop/other/k230-f407-transport-car-final`, branch `ops/hw-ports` (checked out
and claimed by the lead; no `.ops/tools/ops.py` command, no push, no branch switch, leave
`.ops/tasks/hw-ports.json` alone). Python: `.venv/bin/python` (3.11 with numpy, OpenCV,
onnxruntime, pyserial) or the bare `python3.11` used before; the default suites must pass
with both. Commit in logical steps.

## Why

The firmware can talk to the K230 and nothing else: wheels, IMU, radar UART, buttons and
telemetry are unbound because the wiring facts are unknown, and the user cannot provide them
yet. The goal is that every remaining step needs only a person at the car: a PC tool per
device that collects the facts without flashing anything, device drivers that are already
written and tested against a model (and can be run from the PC against the real device, as
`radar_probe` does for the radar), and an STM32 port that binds each device from
`config/board.json` the moment its entry stops being `UNKNOWN`.

Safety rule that must hold in every build: the car cannot command a wheel unless
`config/board.json` `wheel_output` is 1. It stays 0 in this task.

## Settled inputs (lead-authored, do not change; report contradictions)

- `docs/contracts/zdt-bus.md`: frames, driver behaviour, motor model, list of unverified
  assumptions. `LEGACY` frames are byte-exact from the old firmware; `RECALLED` ones are
  unverified, so everything that parses a reply must tolerate a different answer (count it,
  never hang, never crash) and the probe must print unknown replies raw.
- Existing codecs: `firmware/core/drivers/zdt_frame.{h,c}`, `yahboom_imu.{h,c}`.
- Frozen: `firmware/legacy/`, `firmware/port/stm32/cube/`, `docs/hardware/radar/original/`.

## Part A: `firmware/core/drivers/zdt_bus.{h,c}`

```c
#define ZDT_BUS_WHEELS 4
typedef struct {
    uint8_t  address[ZDT_BUS_WHEELS];   /* front-left, front-right, rear-left, rear-right */
    uint8_t  accel;                     /* speed-frame acceleration byte */
    uint8_t  ack;                       /* 1: write commands are answered and waited for */
    uint8_t  sync;                      /* 1: speed and position frames buffered + broadcast trigger */
    uint16_t period_ms, reply_timeout_ms, feedback_timeout_ms;
    uint32_t counts_per_rev, steps_per_rev;
    uint16_t move_rpm, move_settle_ms;
    uint32_t move_tol_counts;
} ZdtBusConfig;
typedef struct {
    uint32_t cycles, overruns, timeouts, stray, replies, errors; /* errors: E2/EE answers */
    uint32_t last_set_ms;               /* receive time of the newest complete position set */
} ZdtBusStats;
typedef struct ZdtBus ZdtBus;            /* full definition in the header, no heap */

void   ZdtBus_DefaultConfig(ZdtBusConfig *out);
bool   ZdtBus_Init(ZdtBus *bus, const ZdtBusConfig *config, uint32_t now_ms);  /* false: invalid config */
void   ZdtBus_SetRpm(ZdtBus *bus, const float rpm[ZDT_BUS_WHEELS]);
bool   ZdtBus_MoveRel(ZdtBus *bus, const int32_t counts[ZDT_BUS_WHEELS], uint32_t move_id);
void   ZdtBus_Enable(ZdtBus *bus, bool on);
/* Once per millisecond. `rx` are the bytes received since the previous call. Returns the
 * number of bytes written to `tx` (one whole frame or 0); the caller must send them all. */
size_t ZdtBus_Step(ZdtBus *bus, uint32_t now_ms, const uint8_t *rx, size_t rx_bytes,
                   uint8_t *tx, size_t tx_capacity);
bool   ZdtBus_Read(ZdtBus *bus, WheelSample *out);      /* ports.h semantics, each set once */
const ZdtBusStats *ZdtBus_Stats(const ZdtBus *bus);
```

Behaviour is contract section 3. Defaults: period 10, reply timeout 3, feedback timeout 100,
counts 65536, steps 3200, move rpm 60, settle 50, tolerance 200, accel 0, ack 0, sync 1,
addresses 1..4. The driver works in the motor frame: no sign table (the core's mecanum layer applies `vehicle.wheels.sign`). Unsigned-subtraction time arithmetic (tests cross the
32-bit wrap). `WheelSample` comes from `ports.h`.

## Part B: motor model `firmware/host/zdt_sim.{h,c}` and harness

Contract section 4. C, host only (never in the ARM build). A ctypes harness
`host/sim/kin/zdt_client.py` (built through `tools.hostcc`, like `radar_client.py`) exposes
the driver and the model to Python: step both on a virtual clock with byte-time accounting,
set model options, read stats, actual motor rpm and positions.

Tests `firmware/tests/test_zdt_bus.py` (assert on bytes and observable state):
1. Golden bytes: the speed frames for rpm (10.4, -10.6, 3000.9, 0) equal
   `Zdt_EncodeSpeed` output and the legacy layout; rounding and the 3000 clamp.
2. One cycle on the wire with `ack=0, sync=1`: exact frame order (4 speed, trigger, 4 reads),
   one frame in flight at a time, the cycle completes in under 10 ms of bus time at 115200.
3. `ack=1` with an answering model: every write waits for its answer; with a model that does
   not answer writes: each wait ends at the timeout, `timeouts` counts, reads still happen.
4. Feedback: `ZdtBus_Read` is false before the first complete set, true once per set, pulses
   are the motor counts, `ms` is the newest receive time; one silent address makes it false
   after `feedback_timeout_ms` and true again within two cycles after the address answers.
5. Garbage, truncated and wrong-address answers: counted in `stray`, never accepted, driver
   keeps cycling. Random byte streams for 10^5 steps: no crash, no hang (frame offered at
   least every 2 periods).
6. Relative move: frames, no speed frames while active, `move_done` only after all four are
   inside the tolerance for the settle time, `SetRpm` aborts it within one period, a second
   `MoveRel` with the same id is a no-op that returns true, a new id while active replaces it.
7. Enable/disable sequences as in the contract; nothing but reads before the first `SetRpm`.
8. Closed loop with the model: command 60 rpm on all wheels for 2 s; position difference
   between first and last sample matches 60 rpm within one count per ms of timestamp error;
   `overruns == 0`.
9. Clock wrap: all of the above timing still holds when `now_ms` starts at `0xFFFFF000`.
Mutation checks (revert each): rounding to truncation, direction bit inverted, reply
accepted for the wrong address, timeout never expiring, speed frames sent during a move.

## Part C: wheel bus in the kin rig

- `firmware/host/host_car.c`: `Host_Configure("wheel_bus", 1)` routes the wheel ports through
  one `ZdtBus` and the model; each `Host_Step` runs the bus for the elapsed milliseconds before
  `Car_Step`. `Host_Configure` keys `zdt.ack`, `zdt.accel`, `zdt.sync`, `zdt.period_ms`,
  `zdt.silent_address`. Default (0) is today's direct port, bit-identical behaviour.
- With the bus on: the speed the plant integrates is the model's actual motor speed (exported
  per step), and the `WheelSample` the core reads comes only from bytes the driver parsed.
  `pulses_per_rev` must be 65536 in that mode (set it together, reject a mismatch).
- `Rig(..., wheel_bus=None)` / scenario key `wheel_bus` (dict of the options above; presence
  enables it). Telemetry records and replays the same port values as before (I/O frames are at
  the port boundary, so replay must stay exact; prove it with one recorded run).
- New measurement, `python -B tools/run.py sim audit --wheel-bus [--json]`: the six nominal runs
  with the bus on, reporting per run: outcome, `elapsed_ms`, clean, lane minimum clearance,
  bus overruns/timeouts, and the same run's numbers without the bus. Do not tune anything to
  make these pass; if a run fails or loses clearance, report it with the cause you can see
  (dock precision from 1-rpm quantisation, feedback delay, relative-move behaviour).
- Tests in `host/tests/test_wheel_bus_rig.py`: default rig unchanged (the six audit timings
  70340, 76460, 86170, 70310, 70520, 75260 still hold); a bus run reaches DONE or is reported
  as a finding (use `expectedFailure` only with the measured numbers in the message, and tell
  me); a silent motor address keeps the car in BOOT with self-check `WHEEL`; a motor that goes
  silent while driving stops the car through the existing wheel-dropout path.

## Part D: STM32 port

Files under `firmware/port/stm32/` (not `cube/`). Keep `port_car.c` as the composition root.

1. `port_uart.{h,c}`: a byte channel over one HAL UART: `PortUart_Open(channel, "USART6", baud)`,
   `PortUart_Read(channel, buffer, capacity)`, `PortUart_Write(channel, data, size)` (false
   while the previous transmission is in flight), error recovery as the vision link has today
   (restart every 20 ms after a UART error), counters. Names resolved at run time from the
   config string: `USART1`, `USART2`, `USART3`, `USART6` use the Cube handles; `UART4`, `UART5`
   are initialised by the port itself (clock, GPIO alternate function, NVIC, IRQ handler; pins
   UART5 PC12/PD2 AF8, UART4 PA0/PA1 AF8). RX is a circular DMA ring where the Cube project
   gives the UART an RX DMA stream (the port may switch that stream to circular mode at run
   time), otherwise byte interrupts into a ring; TX by DMA where available, else interrupt.
   The existing vision link moves onto this channel with unchanged behaviour.
2. `port_gpio.{h,c}`: `PortPin_Open("PE3", pull)`, `PortPin_Read`. Pin names parsed at run time.
3. Bindings in `port_car.c`, each active only when its config entries are known:
   - radar: `board.radar_uart` + `radar_baud` -> `radar_read/radar_write`;
   - IMU: `board.imu_uart` + new `imu_baud` -> bytes into `YahboomImu_Feed`, `imu_take` from
     `YahboomImu_Take`; calibration matrix from the generated config (identity today);
   - telemetry: `board.telemetry_uart` + new `telemetry_baud` -> `telemetry`;
   - buttons: `start_button_pin`, `zone_switch_pin`, `estop_pin` plus new
     `*_active_level` entries (0/1), 20 ms debounce; an unbound estop keeps reporting
     active (fail safe, as today), an unbound start button never presses;
   - wheels: `board.wheel_uart` (new, `ASSUMED` "USART1", note "legacy bsp_usart.c"),
     `wheel_addresses` (`ASSUMED` [1,2,3,4]), `wheel_ack`, `wheel_counts_per_rev`,
     `wheel_steps_per_rev` (all three `UNKNOWN`), and `wheel_output` (`ASSUMED` 0, note
     "set to 1 only after RB-H1; 0 keeps every wheel command off the wire"). The 1 ms
     `OS_MotorCallback` task steps `ZdtBus`. With `wheel_output` 0 or any wheel entry unknown
     the driver is not started and `wheels_set_rpm` returns false, as today.
   - arm ports stay unbound.
4. Replace `board.wheel_bus` by the entries above. `firmware/board/car_config.c` keeps
   `radar.confirmed` tied to `radar_uart`.
5. Host tests of the port logic with a HAL shim (extend the shim idea of
   `firmware/tests/c/radar_ref/`): name parsing (valid, invalid, lower case rejected), ring
   wrap-around and overflow counting, write refused while busy, error -> restart after 20 ms,
   debounce, estop fail-safe when unbound, and "no byte is ever written to the wheel UART when
   `wheel_output` is 0" for a run of 1000 steps with nonzero rpm requests. Put them in
   `firmware/tests/test_port_stm32.py`.
6. ARM Release build must pass with the default config (everything unbound except vision) and
   with a test override that binds everything (`radar_uart` "UART5", `imu_uart` "UART4",
   `telemetry_uart` "USART6", pins "PE2"/"PE3"/"PE4", wheel entries filled, `wheel_output` 1);
   provide the override as `config/overrides/bench-all-bound.json` plus a `gen-config
   --override FILE --out DIR` option so the default generated files stay untouched. Report
   FLASH/RAM for both builds. The override build is a compile check only and must say so in
   its file header.

## Part E: bench tools (pyserial imported inside `main` only; loops testable with fake ports)

`host/tools/zdt_probe.py`:
```text
python -B -m host.tools.zdt_probe --port PORT [--baud 115200] [--out log.txt] scan [--addresses 1-8]
... info --address N
... watch [--addresses 1-4] [--seconds 10]
... jog --address N --rpm 30 --seconds 1 --i-am-present
... drive [--addresses 1,2,3,4] [--signs 1,-1,1,-1] --rpm 30 --seconds 2 --i-am-present [--ack 0|1]
```
- `scan`: for each address send read-version, read-position, read-flags, read-parameters; print
  what answered, the decoded fields where the answer has the contract's shape, and every
  answer as raw hex. Never sends a motion or enable frame.
- `watch`: polls positions and prints counts and turns; ends with the per-address difference
  (turn a wheel by hand one revolution to read counts per revolution).
- `jog`: one motor, speed frame then stop frame (and a zero-speed frame), positions before and
  after, measured direction. Refuses without `--i-am-present`, refuses rpm above 120 and more
  than 5 s. Ctrl-C sends the stop sequence.
- `drive`: runs the car's C driver (`zdt_client`) against the real bus on a 1 ms loop: all four
  wheels at the given rpm, then stop; reports cycle count, overruns, timeouts, stray bytes,
  feedback period, measured rpm per wheel from the feedback. Same refusals and stop-on-exit.
- The log is `<ms> <T|R> <hex>` per chunk. Help text states which commands move a motor and
  that the wheels must be off the ground.
- Exit code 0 only when every addressed motor answered.

`host/tools/imu_probe.py`:
```text
python -B -m host.tools.imu_probe --port PORT [--baud N | --scan-baud] [--seconds 20] [--out imu.bin] [--turn]
```
Runs the C parser (`yahboom_imu.c` through a ctypes harness) on the live stream: group rate,
checksum and incomplete counts, at-rest mean and standard deviation of each gyro axis and the
accelerometer norm. `--scan-baud` tries 9600, 115200, 230400, 460800, 921600 for 2 s each and
reports where valid groups appear. `--turn` asks the operator to rotate the car 90 degrees
counter-clockwise and reports the integrated angle of each axis (which axis and sign is yaw).
`--replay imu.bin` reruns a saved stream.

Tests `host/tests/test_bench_tools.py` with fake ports wired to the motor model and to a
synthetic IMU stream (clean, noisy, wrong baud = garbage): every subcommand, the refusals, the
stop sequence on interrupt, unknown replies printed raw, exit codes.

Add the tools to `AGENTS.md`.

## Not in scope

Runbooks, `docs/hardware/`, `docs/plan/`, `docs/handoff/HANDOFF.md` (the lead writes them),
arm actuators, CAN, anything under `host/sim/blender/` (the lead is investigating there; if
your change breaks an import in that tree, fix only the import).

## Verification and report

Final gate, once: the four macOS suites (`tools/run.py test`), Linux GCC firmware + host
suites (image `k230-f407-host-gcc`), `gen-config --check`, `import_legacy --verify`, lane and
edge audits, `gen_radar_vectors --check`, `sim audit` (six timings unchanged), ARM Release
default build and override build. Baseline on `main` 8817b20: firmware 333, legacy 12, k230
115 (3 skipped), host 190 (4 skipped), ARM FLASH 112168 / RAM 51056, config_id ee0b8356.

Write `evidence/m1/hw-ports.json` (format of `evidence/m3/m3-1.json`): commands and results,
ARM sizes, the `--wheel-bus` audit table, mutation list, changed expectations, deviations,
not verified. Report back the same, plus open questions. Do not describe a check as done
unless you ran it in this session.
