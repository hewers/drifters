//! IMU interrupt → engine → output, under Embassy.
//!
//! The same firmware as `examples/rtic-imu`, built on Embassy's executors:
//!
//! ```text
//!  EXTI0 (IMU data-ready)     priority 1  read, timestamp, try_send ──┐
//!  USART2 (GNSS receiver)     priority 2  parse, try_send ──────────┐ │
//!                                                                   ▼ ▼
//!  fuse, InterruptExecutor    priority 3  drain fixes, add_imu, signal ──┐
//!                                                                        ▼
//!  main, thread mode          lowest      wait for a solution, send it on
//! ```
//!
//! Lower numbers preempt higher ones. Embassy's executors are cooperative: a
//! task runs until it awaits. A filter step is a few milliseconds of
//! arithmetic with nothing to await, so a filter task sharing an executor with
//! anything else holds it up for that long. Here the filter has an
//! `InterruptExecutor` to itself, which the IMU and receiver handlers preempt
//! and which preempts telemetry. That is the whole of the design, and it is the
//! one rule this example exists to show. The other three it shares with the
//! RTIC example: the handlers do no filtering, nothing on the producing side
//! waits, and a late fix is applied anyway, by `RewindEngine`.
//!
//! The filter task runs on an executor `main` did not start from, so it is
//! spawned through a `SendSpawner`, which takes only tasks whose futures are
//! `Send`. The engine lives inside that future, so this compiles only because
//! every drifters engine is `Send`, which drifters checks at compile time.
//!
//! The hardware is simulated (`sim.rs`, shared with the RTIC example), so that
//! this runs under QEMU and checks its own answer: `cargo run --release` exits 0
//! if the solution ends within 10 cm of the truth with no sample dropped and
//! every fix applied. On a board, `embassy-stm32` replaces the PAC, real drivers
//! replace `sim::Imu` and `sim::Receiver`, and the `SysTick` handler goes.

#![no_std]
#![no_main]

#[path = "../../rtic-imu/src/sim.rs"]
mod sim;

use core::sync::atomic::{AtomicU32, Ordering};

use cortex_m::peripheral::NVIC;
use cortex_m::peripheral::scb::SystemHandler;
use cortex_m::peripheral::syst::SystClkSource;
use cortex_m_rt::exception;
use cortex_m_semihosting::{debug, hprintln};
use defmt_rtt as _;
use embassy_executor::{InterruptExecutor, Spawner};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;
use panic_semihosting as _;
use stm32f4::stm32f405::{Interrupt, interrupt};

use drifters_core::estimator::PvaStd;
use drifters_core::math::Real;
use drifters_core::rewind::FixOutcome;
use drifters_core::time::GpsTime;
use drifters_core::types::{GnssFix, ImuSample, NavState};
use drifters_eskf::{GinsOptions, RewindEngine};

/// The engine: the ESKF, wrapped so that a fix arriving after its epoch is
/// still applied at it. Sized as in the RTIC example, whose README derives it.
type Engine = RewindEngine<32, 4>;

/// IMU samples the queue holds while the filter is busy, and fixes.
const IMU_QUEUE: usize = 32;
const GNSS_QUEUE: usize = 2;

/// Core clock, Hz: QEMU's `netduinoplus2` runs the STM32F405 at its maximum.
const SYSCLK_HZ: u32 = 168_000_000;

/// NVIC priorities. The STM32F4 implements the top four bits, so these are
/// levels 0 to 3; a lower number preempts a higher one.
const HARDWARE_PRIORITY: u8 = 0x00;
const IMU_PRIORITY: u8 = 0x10;
const GNSS_PRIORITY: u8 = 0x20;
const FUSION_PRIORITY: u8 = 0x30;

/// What the filter publishes after every sample.
#[derive(Clone, Copy)]
pub struct Solution {
    pub state: NavState,
    pub std: PvaStd,
    /// Fixes applied by rewinding, and the longest replay that took.
    pub rewinds: u32,
    pub longest_replay: u32,
    /// Fixes applied on arrival, their epoch still ahead of the filter.
    pub queued: u32,
    /// Fixes refused: older than the rewind window covers.
    pub stale: u32,
}

/// The handlers' queues into the filter. Sending never waits: `try_send`.
static IMU_SAMPLES: Channel<CriticalSectionRawMutex, ImuSample, IMU_QUEUE> = Channel::new();
static GNSS_FIXES: Channel<CriticalSectionRawMutex, GnssFix, GNSS_QUEUE> = Channel::new();
/// The latest solution. A `Signal` holds one value and a new one replaces it,
/// so a slow consumer sees the newest solution and the filter never waits.
static SOLUTION: Signal<CriticalSectionRawMutex, Solution> = Signal::new();

/// The filter's executor, run from the UART4 interrupt, which nothing else
/// uses on this board.
static FUSION: InterruptExecutor = InterruptExecutor::new();

/// Samples queued and not yet taken, and the most at once.
static BACKLOG: AtomicU32 = AtomicU32::new(0);
static BACKLOG_PEAK: AtomicU32 = AtomicU32::new(0);
/// Samples and fixes dropped because their queue was full.
static DROPPED_SAMPLES: AtomicU32 = AtomicU32::new(0);
static DROPPED_FIXES: AtomicU32 = AtomicU32::new(0);
/// **Simulation only.** Hardware clock ticks, one per IMU period.
static TICKS: AtomicU32 = AtomicU32::new(0);

/// The filter's configuration, as in the RTIC example: the vehicle's true
/// starting state stands in for an alignment.
fn options() -> GinsOptions {
    let start = sim::truth(sim::DT);
    let mut options = GinsOptions::default().with_initial_state(
        start.position,
        start.velocity,
        start.attitude.euler(),
    );
    options.antenna_lever_arm = drifters_core::math::Vec3::ZERO;
    options
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut core = cortex_m::Peripherals::take().expect("taken once");
    // SAFETY: priorities are set before any of these interrupts can fire, so
    // no priority-based critical section is running to be broken.
    unsafe {
        core.SCB
            .set_priority(SystemHandler::SysTick, HARDWARE_PRIORITY);
        core.NVIC.set_priority(Interrupt::EXTI0, IMU_PRIORITY);
        core.NVIC.set_priority(Interrupt::USART2, GNSS_PRIORITY);
        core.NVIC.set_priority(Interrupt::UART4, FUSION_PRIORITY);
        NVIC::unmask(Interrupt::EXTI0);
        NVIC::unmask(Interrupt::USART2);
    }
    defmt::info!("started: {}", options());

    // The filter's executor. `start` unmasks its interrupt.
    let fusion = FUSION.start(Interrupt::UART4);
    fusion.spawn(fuse().expect("fuse is spawned once"));

    // **Simulation only.** Start the hardware's clock: one tick per IMU period.
    core.SYST.set_clock_source(SystClkSource::Core);
    core.SYST
        .set_reload(SYSCLK_HZ / sim::IMU_RATE_HZ as u32 - 1);
    core.SYST.clear_current();
    core.SYST.enable_interrupt();
    core.SYST.enable_counter();

    telemetry().await
}

/// The filter. It awaits the next sample, takes every fix waiting, steps the
/// engine, and signals the solution. The engine is a local of this async
/// function, so it lives in the task's statically allocated future, not on a
/// stack.
#[embassy_executor::task]
async fn fuse() {
    let mut engine = Engine::new(options()).expect("valid configuration");
    let (mut rewinds, mut queued, mut stale) = (0_u32, 0_u32, 0_u32);

    // Every sample is either taken here or dropped by the handler.
    let mut taken = 0_u64;
    while taken + u64::from(DROPPED_SAMPLES.load(Ordering::Relaxed)) < sim::SAMPLES {
        let sample = IMU_SAMPLES.receive().await;
        taken += 1;
        BACKLOG.fetch_sub(1, Ordering::Relaxed);

        // Fixes first: one that arrived with this sample may belong inside it.
        while let Ok(fix) = GNSS_FIXES.try_receive() {
            match engine.add_gnss(fix) {
                Ok(outcome @ FixOutcome::Rewound { .. }) => {
                    rewinds += 1;
                    defmt::debug!("fix at {}: {}", fix.time, outcome);
                }
                Ok(FixOutcome::Queued | FixOutcome::Replaced) => queued += 1,
                Ok(outcome) => {
                    stale += 1;
                    defmt::warn!("fix at {} not applied: {}", fix.time, outcome);
                }
                Err(e) => defmt::error!("update failed: {}", e),
            }
        }
        if let Err(e) = engine.add_imu(sample) {
            defmt::error!("propagation failed: {}", e);
        }

        let filter = engine.engine();
        SOLUTION.signal(Solution {
            state: filter.nav_state(),
            std: filter.pva_std(),
            rewinds,
            longest_replay: engine.longest_replay(),
            queued,
            stale: stale + engine.stale_fix_count(),
        });
    }

    let filter = engine.engine();
    finish(
        &filter.nav_state(),
        taken,
        rewinds + queued,
        filter.is_healthy(),
    );
}

/// The consumer of the solution, once a second of navigation time: an
/// autopilot's input, a radio link, a log. It runs in thread mode, whenever
/// the filter is waiting for its next sample.
async fn telemetry() -> ! {
    let mut next = 1.0;
    loop {
        let s = SOLUTION.wait().await;
        let t = seconds(s.state.time);
        if t < next {
            continue;
        }
        next = Real::floor(t) + 1.0;
        let [lat, lon, height] = s.state.position().to_degrees_array();
        let v = s.state.velocity();
        let sigma = s.std.position;
        hprintln!(
            "t={:6.2} lat={:.8} lon={:.8} h={:.3} v=[{:.3} {:.3} {:.3}] \
             sigma_h={:.3} err_h={:.3} rewound={} queued={} stale={} \
             longest={} backlog_peak={} dropped={}",
            t,
            lat,
            lon,
            height,
            v.n,
            v.e,
            v.d,
            Real::hypot(sigma.x, sigma.y),
            horizontal_error(&s.state),
            s.rewinds,
            s.queued,
            s.stale,
            s.longest_replay,
            BACKLOG_PEAK.load(Ordering::Relaxed),
            DROPPED_SAMPLES.load(Ordering::Relaxed),
        );
    }
}

/// The IMU's data-ready line. Read, stamp, queue, return.
#[interrupt]
fn EXTI0() {
    static mut IMU: Option<sim::Imu> = None;
    let reading = IMU.get_or_insert_with(sim::Imu::new).read();
    let time = sim::IMU_EPOCH.add_nanos((reading.count * sim::DT_NANOS) as i64);
    let sample = ImuSample::from_rates(time, sim::DT, reading.gyro, reading.accel);
    match IMU_SAMPLES.try_send(sample) {
        Ok(()) => {
            let depth = BACKLOG.fetch_add(1, Ordering::Relaxed) + 1;
            BACKLOG_PEAK.fetch_max(depth, Ordering::Relaxed);
        }
        Err(_) => {
            DROPPED_SAMPLES.fetch_add(1, Ordering::Relaxed);
        }
    }
}

/// The receiver's UART. A real handler feeds bytes to a parser and queues a
/// fix when one completes.
#[interrupt]
fn USART2() {
    static mut RECEIVER: sim::Receiver = sim::Receiver::new();
    if let Some(fix) = RECEIVER.poll() {
        if GNSS_FIXES.try_send(fix).is_err() {
            DROPPED_FIXES.fetch_add(1, Ordering::Relaxed);
        }
    }
}

/// Runs the filter's executor.
#[interrupt]
fn UART4() {
    // SAFETY: this is the interrupt `FUSION` was started on, and nothing else
    // calls it.
    unsafe { FUSION.on_interrupt() }
}

/// **Simulation only.** The hardware's clock: raises the IMU's data-ready
/// interrupt every 10 ms, and the receiver's UART interrupt 120 ms after each
/// whole second. Highest priority, so that the application cannot hold the
/// hardware up. Two seconds after the last sample it ends the run as a
/// failure, if the filter has not already ended it.
#[exception]
fn SysTick() {
    let n = u64::from(TICKS.fetch_add(1, Ordering::Relaxed)) + 1;
    if n <= sim::SAMPLES {
        NVIC::pend(Interrupt::EXTI0);
        if sim::fix_due(n) {
            NVIC::pend(Interrupt::USART2);
        }
    } else if n == sim::SAMPLES + 2 * sim::IMU_RATE_HZ {
        hprintln!(
            "the filter did not finish: {} samples dropped, backlog {}",
            DROPPED_SAMPLES.load(Ordering::Relaxed),
            BACKLOG.load(Ordering::Relaxed),
        );
        debug::exit(debug::EXIT_FAILURE);
    }
}

/// Seconds since IMU sample zero.
fn seconds(time: GpsTime) -> f64 {
    time.seconds_since(sim::IMU_EPOCH)
}

/// **Simulation only**: the horizontal distance from the truth, meters.
fn horizontal_error(state: &NavState) -> f64 {
    let truth = sim::truth(seconds(state.time)).position;
    let error = state.position().ned_from(truth);
    Real::hypot(error.n, error.e)
}

/// Report, and exit QEMU with whether the run did what it should.
fn finish(state: &NavState, taken: u64, applied: u32, healthy: bool) {
    let error = horizontal_error(state);
    let dropped = DROPPED_SAMPLES.load(Ordering::Relaxed) + DROPPED_FIXES.load(Ordering::Relaxed);
    let peak = BACKLOG_PEAK.load(Ordering::Relaxed);
    hprintln!(
        "done: {} of {} samples filtered, {} of {} fixes applied, horizontal error {:.3} m, \
         backlog peak {} of {}, {} dropped",
        taken,
        sim::SAMPLES,
        applied,
        sim::FIXES,
        error,
        peak,
        IMU_QUEUE,
        dropped,
    );
    let pass = healthy && error < 0.10 && dropped == 0 && applied as u64 == sim::FIXES;
    debug::exit(if pass {
        debug::EXIT_SUCCESS
    } else {
        debug::EXIT_FAILURE
    });
}
