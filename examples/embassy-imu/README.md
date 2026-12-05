# IMU interrupt → engine → output, under Embassy

The [RTIC example](../rtic-imu/README.md) built on Embassy instead: an IMU
data-ready interrupt, a GNSS receiver whose fixes arrive late, the filter in a
task of its own, and the solution published for whatever consumes it. It runs on
QEMU's STM32F405 board, shares the RTIC example's simulated vehicle and sensors
(`../rtic-imu/src/sim.rs`), and checks its own result.

```text
 EXTI0 (IMU data-ready)     priority 1  read, timestamp, try_send ──┐
 USART2 (GNSS receiver)     priority 2  parse, try_send ──────────┐ │
                                                                  ▼ ▼
 fuse, InterruptExecutor    priority 3  drain fixes, add_imu, signal ──┐
                                                                       ▼
 main, thread mode          lowest      wait for a solution, send it on
```

## Running it

It needs the `thumbv7em-none-eabihf` target and `qemu-system-arm` 8.x;
[`scripts/install-qemu.sh`](../../scripts/install-qemu.sh) puts one on `PATH`
without root.

```bash
cd examples/embassy-imu && cargo run --release
```

It prints one telemetry line a second and a summary, and exits 0 if the solution
ends within 10 cm of the truth with no IMU sample dropped and every fix applied.
CI runs it on every push. Its numbers are the RTIC example's, as they should
be: the same sensors through the same engine.

```text
t=  2.00 … sigma_h=0.895 err_h=0.026 rewound=1 queued=0 stale=0 longest=15 backlog_peak=5 dropped=0
…
t= 19.00 … sigma_h=0.033 err_h=0.032 rewound=18 queued=0 stale=0 longest=27 backlog_peak=8 dropped=0
done: 2000 of 2000 samples filtered, 19 of 19 fixes applied, horizontal error 0.028 m, backlog peak 8 of 32, 0 dropped
```

## What it shows

**The filter gets an executor of its own.** Embassy's executors are
cooperative: a task runs until it awaits. `add_imu` has nothing to await. It is
a few milliseconds of arithmetic on a Cortex-M4 (see the README's table of work
per IMU sample), and a late fix replays up to 27 of them in one call. On an
executor shared with other tasks, every one of them would wait that long. Here
`fuse` runs on an `InterruptExecutor` started on UART4, an interrupt nothing else
uses. The IMU and receiver handlers preempt it, and it preempts `main`. This is
the same arrangement as RTIC's priorities, and it is the part of this example
that matters most on Embassy.

**The engine is `Send`, which is what lets it go there.** A task spawned onto an
interrupt executor from `main` goes through a `SendSpawner`, which takes only
`Send` futures. The engine is a local of `fuse`, so it is part of that future.
drifters checks at compile time that every engine is `Send + Sync + Copy +
'static` (see the README's "Using drifters with async runtimes"), so this
cannot stop compiling because of a change inside the library.

**The engine lives in a static, not on a stack.** An async function's locals
are fields of its future, and Embassy allocates each task's future statically.
The 10 KiB `RewindEngine` is therefore static memory, as RTIC's task-local
`static` is in the other example.

**The solution is a `Signal`.** A `Signal` holds one value, and a new one
replaces it, so the filter never waits for telemetry and telemetry always reads
the newest solution. Telemetry runs once a second of navigation time, whenever
the filter is waiting for its next sample.

**Nothing waits on the producing side, and every fix is applied.** The handlers
call `try_send` and count what a full queue drops. `RewindEngine` applies each
fix at its epoch although it arrives 120 ms late. The RTIC example's README
explains both, and derives the queue's size from the longest rewind.

**No `embassy-time`.** Nothing here sleeps, so the example needs no time driver.
QEMU's SysTick stands in for the sensors' clocks, raising the IMU's interrupt
every 10 ms and the receiver's 120 ms after each second.

## On a board

- Replace the PAC with `embassy-stm32`, bind the IMU's data-ready EXTI line and
  the receiver's UART with its interrupt bindings, and keep the handlers as
  short as these.
- Replace `sim::Imu` and `sim::Receiver` with real drivers, map the IMU's sample
  counter to GPS time on the receiver's time pulse, and delete the `SysTick`
  handler and the `finish` call.
- Send telemetry to a UART instead of semihosting. If it should run on a timer
  rather than on navigation time, add `embassy-time`, whose driver
  `embassy-stm32` provides.
