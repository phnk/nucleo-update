# Dynamic software update of a control loop: Nucleo-F401RE proof of concept

A closed control loop on a breadboard. The main control algorithm is updated
while the loop keeps running; a degraded controller covers the interruption.

## The circuit

```
            R1 10k
 D7 (PA8) ──/\/\/──┬────────────── A0 (PA0)     actuator: 16 kHz PWM (TIM1)
                   │                             sensor:   ADC, every 1 ms
                  ═══ C 10µF                     plant:    first order, tau ≈ 77 ms
                   │
                  GND
 D6 (PB10) ──/\/\/─┘   R2 33k (22k-47k is fine)  disturbance: square wave from TIM2,
                                                 0 / 3.3 V, 2 s period
```

The disturbance comes from a hardware timer, so it keeps changing the plant no
matter what the CPU is doing, like the physical world. Change C to change the
speed of the plant (1 µF = 10x faster, 100 µF = 10x slower).

## Setup and use

```sh
sudo apt install gcc-arm-none-eabi stlink-tools make picocom python3-serial python3-matplotlib
sudo usermod -aG dialout $USER     # then log out and back in

make flash               # once: the base (main.cpp)
make update              # send update.cpp to the running board
make log                 # download the last update's log: build/log.csv + build/log.png
make cmd C="status"      # send a command (or use `make monitor`, quit: Ctrl-A Ctrl-X)
```

Close picocom before `make update`, `make log` or `make cmd`.

Commands: `status`, `sp <mV>` (setpoint, default 1500), `dmax <ms>`
(Delta_max, default 200), `dist <ms>` (disturbance period, 0 = off),
`naive <0|1>`, `inject <crash|overrun|none>`, `log`.

## How an update works

| Phase | Main controller | What happens |
|---|---|---|
| receive | old version runs | upload arrives over serial into a buffer (interrupt-driven), checksum checked |
| load | old version runs | copied into the free RAM slot (A or B; there are two builds of update.cpp, one per slot) |
| stage | old version runs | written to the free flash sector, *not* committed yet |
| estimate (R6) | old version runs | `migrate()` timed on a snapshot of the running state; refused if the estimate > Delta_max |
| **switch out** | **degraded** | Delta starts. The degraded P controller takes over from the last output |
| **migrate** | **degraded** | `migrate()` converts the old state into the new layout (tau_s) |
| **switch in** | new version | `resume()` re-establishes inputs, the new `step()` takes over. Delta ends |
| commit | new version runs | one flash word marks the new version as the one to start after a reset |

Failures:
- **Overrun:** the control interrupt watches Delta. If Delta reaches
  Delta_max, it switches back to the old version itself, then sends the
  update procedure to its recovery code. There's no reset.
- **Crash in the update procedure:** the fault handler sends it to the same
  recovery code. The old version is untouched: its code is in the other slot
  and its state in its own buffer.
- **Invalid upload, state that can't be converted, estimate too high, flash
  error:** refused before the switch. Delta = 0.

Everything that runs while flash is busy (interrupt handlers, the degraded
controller, flash routines, the vector table) runs from RAM, so the control
loop never stalls. `make` checks this automatically (`dsu.py check`).

## Experiments

```sh
make update && make log                      # normal update
make cmd C="naive 1"; make update; make log  # baseline: output frozen during Delta,
make cmd C="naive 0"                         #   flash written inside Delta, no watchdog
make cmd C="inject overrun"; make update; make log   # watchdog rollback at Delta_max
make cmd C="inject crash";   make update; make log   # crash recovery without reset
```

The log holds 1 s before and 2 s after the first update since the last
`make log`, so run `make log` after each update you want to keep. `status`
shows the control interrupt's worst latency and duration, separately for idle
and during updates (R7).

## Writing a new controller version

Edit `update.cpp`: change `VERSION`; if you change `State`, change
`STATE_VERSION` and make `migrate()` convert from the previous layout. Return
`false` from `migrate()` for layouts you can't convert: the update is then
refused instead of losing state. The interface and its rules are in `api.hpp`.

## Requirements: status

Tested in an emulator (QEMU, STM32F405), which models the CPU, interrupts,
timers, UART and RAM, but not flash writes, GPIO or real ADC values. Flash
writes were tested with RAM standing in for the two flash sectors. Not yet
run on the real board.

| | Status | How |
|---|---|---|
| R1 | met | watchdog in the control interrupt: Delta never exceeds Delta_max (tested: rollback at exactly 300 ms) |
| R2 | met | the degraded controller runs during Delta; control interrupt in RAM, so flash writes don't stall it |
| R3 | met | the main control algorithm itself is replaced |
| R4 | met | `migrate()` converts state explicitly, or the update is refused; on rollback the old state is untouched |
| R5 | met, see note 3 | serial input is buffered by interrupt during Delta and processed after; overflows are counted (`status`); `resume()` re-establishes inputs |
| R6 | met, see note 2 | measured dry run x2 or the declared budget, whichever is larger, + 2 ms |
| R7 | met | idle cost: a few checks in the control interrupt; measured by `status` |
| R8 | met | no reset or reflash for updates, rollbacks or procedure crashes |
| R9 | met | no OS, no extra hardware |
| R10 | met | crash, overrun, bad upload, unconvertible state, flash errors: all detected, old version keeps running |
| R11 | met | committed version starts after a reset (tested) |

### Where the requirements need a decision

1. **A bug in the new controller itself** (a crash in its `step()` or
   `resume()`, after it took over) is outside the fault model: the paper
   assumes the payload is correct. The base handles it anyway by resetting
   and starting the previous saved version (tested). But that path resets the
   chip, so for that one event R2 and R8 don't hold: the output stops for the
   few ms the reset takes. Either keep the assumption (recommended for this
   paper), or add a shadow phase where the new version runs on live inputs
   without driving the output before it takes over. That catches such
   crashes while the old version is still in charge, but it's a sizeable
   piece of work.
2. **R6 can't promise a *conservative* estimate for arbitrary code.**
   `migrate()` may take longer on the real state than on the snapshot
   (data-dependent loops). The base measures and adds margin, and the
   watchdog turns any underestimate into a clean rollback, so R1 and R10
   still hold. Suggested wording: "Before the update starts, the system must
   have an estimate of the interruption, and must enforce Delta_max during
   the update."
3. **R5 and the shared serial port.** Updates and messages from "other
   systems" share one serial port here. Messages during the interruption are
   buffered and applied afterwards, as R5 requires. A message sent *while
   the upload is being transferred* ends up inside the upload: the checksum
   fails and the upload is refused, but the message is gone. A real system
   would use a separate channel or framed messages. Worth stating as an
   assumption in the paper.
4. **Delta_max(v)** is a single configurable value here (`dmax`), not yet a
   function of the operating point. The hook is `delta_max_ms()` in `main.cpp`,
   which gets y and the setpoint.

## Files

```
main.cpp         the base: I/O, degraded controller, update procedure, logging
update.cpp       the main control algorithm (PI), the part that's updated
api.hpp          the interface between them, and the rules for controllers
dsu.py           PC side: update, cmd, log (+ plot), check
stm32f401re.ld   memory layout of the base (RAM code, slots, saved controllers)
update.ld        memory layout of the controller (built for slot A and slot B)
build/           everything make produces; `make clean` deletes it
```

Memory: base in flash sector 0 (max 16 KB, currently ~11.5 KB); saved
controllers in sectors 1 and 2, used alternately. RAM: slot A `0x20010000`,
slot B `0x20013000` (12 KB each), their state at `0x20016000` / `0x20016400`
(1 KB each).
