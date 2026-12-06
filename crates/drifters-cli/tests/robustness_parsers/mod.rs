//! Arbitrary input through every file reader, and what must survive it.
//!
//! One decoder and one property, used twice: by the `parsers` target in
//! `fuzz/`, which searches for an input that breaks the property, and by
//! `tests/parser_robustness.rs`, which replays seeded inputs and every
//! regression on the stable toolchain.
//!
//! The property: every reader answers, with a value or an error, and never
//! panics. These readers take files that someone downloaded or a receiver
//! wrote, and a file that is truncated, corrupt or hostile is an error
//! message, not a crash. For `drifters-gnss`'s RINEX reader, a published
//! library function, it is what `SECURITY.md` promises. Time and memory are
//! bounded by libFuzzer's timeout and RSS limit.
//!
//! The first byte picks the reader. The second picks how the rest is read.
//! Below 128 the rest is the file itself, which finds what a reader does with
//! garbage. From 128 a valid file is generated from the next few bytes and the
//! remaining bytes edit it, which reaches what lies past the header: random
//! bytes almost never get a reader past its first line.

use std::collections::HashMap;
use std::io::Cursor;

use drifters_cli::gsdc::{GnssOptions, PositionSource, VelocitySource};
use drifters_cli::kfgins::DataError;
use drifters_cli::{comma, differential, gsdc, kfgins, npy, rinex, tdcp, wls};
use drifters_core::frames::Lla;

/// How many readers the first byte chooses between.
pub const READERS: u8 = 10;

/// The second byte at or above which the file is generated rather than given.
pub const GENERATED: u8 = 128;

/// Text that `str::parse::<f64>` turns into a value arithmetic does not like,
/// or that it refuses outright.
const TOKENS: [&str; 14] = [
    "NaN",
    "inf",
    "-inf",
    "1e308",
    "-1e308",
    "1e-320",
    "-0",
    "0",
    "",
    "18446744073709551616",
    "-9223372036854775809",
    "4294967296",
    "1e19",
    "-1e19",
];

/// The same, as values, for the readers given arrays rather than text.
const SPECIAL: [f64; 14] = [
    f64::NAN,
    f64::INFINITY,
    f64::NEG_INFINITY,
    0.0,
    -0.0,
    f64::MAX,
    f64::MIN,
    1e300,
    -1e300,
    5e-324,
    1e10,
    -1e10,
    4.0e9,
    1.8e19,
];

/// Bytes consumed from the front. Running out gives defaults, so a generated
/// file is always complete.
struct Input<'a> {
    bytes: &'a [u8],
}

impl<'a> Input<'a> {
    fn byte(&mut self) -> Option<u8> {
        let (&first, rest) = self.bytes.split_first()?;
        self.bytes = rest;
        Some(first)
    }

    /// A count from `low` to `high` inclusive.
    fn count(&mut self, low: usize, high: usize) -> usize {
        low + usize::from(self.byte().unwrap_or(0)) % (high - low + 1)
    }

    /// A value within `scale` of `center`.
    fn value(&mut self, center: f64, scale: f64) -> f64 {
        center + scale * f64::from(self.byte().unwrap_or(0) as i8) / 128.0
    }

    fn rest(self) -> &'a [u8] {
        self.bytes
    }
}

/// Run one input through the reader it names. The fuzz target's whole body.
pub fn exercise(bytes: &[u8]) {
    let _ = dispatch(bytes, true);
}

/// Generate reader `reader`'s file from `shape` and read it unedited, which
/// must succeed: a generator that drifted from its reader would leave the
/// fuzzer exploring nothing but that reader's first error.
#[allow(dead_code)] // The fuzz target shares this file and has no use for it.
pub fn read_unedited(reader: u8, shape: &[u8]) -> Result<(), String> {
    let mut bytes = vec![reader, GENERATED];
    bytes.extend(shape);
    dispatch(&bytes, false)
}

/// Read `bytes` as an input: what the reader said, as text if it refused.
/// With `edit` unset, the bytes left over after generating a file are ignored
/// rather than applied as edits.
fn dispatch(bytes: &[u8], edit: bool) -> Result<(), String> {
    let mut input = Input { bytes };
    let (Some(reader), Some(mode)) = (input.byte(), input.byte()) else {
        return Ok(());
    };
    let generated = mode >= GENERATED;
    let contents = |input: Input<'_>, make: fn(&mut Input<'_>) -> String| {
        contents(input, generated, edit, make)
    };
    let refused = |e: DataError| e.to_string();
    match reader % READERS {
        0 => {
            let week = week(&mut input);
            let text = contents(input, kfgins_imu);
            kfgins::parse_imu(Cursor::new(text), "fuzz", week).map_err(refused)?;
        }
        1 => {
            let week = week(&mut input);
            let text = contents(input, kfgins_gnss);
            kfgins::parse_gnss(Cursor::new(text), "fuzz", week).map_err(refused)?;
        }
        2 => {
            let text = contents(input, kfgins_nav);
            kfgins::parse_nav(Cursor::new(text), "fuzz").map_err(refused)?;
        }
        3 => {
            let text = contents(input, kfgins_config);
            kfgins::Config::parse(&String::from_utf8_lossy(&text)).map_err(refused)?;
        }
        4 => {
            let text = contents(input, gsdc_imu);
            gsdc::parse_imu(Cursor::new(text)).map_err(refused)?;
        }
        5 => {
            let options = gnss_options(&mut input);
            let lag = input.value(0.0, 0.5);
            let text = contents(input, gsdc_gnss);
            gsdc::parse_gnss(Cursor::new(text), lag, &options).map_err(refused)?;
        }
        6 => {
            let text = contents(input, gsdc_truth);
            gsdc::parse_truth(Cursor::new(text)).map_err(refused)?;
        }
        7 => {
            let file = if generated {
                let file = npy_file(&mut input);
                if edit {
                    edited(file, input.rest())
                } else {
                    file
                }
            } else {
                input.rest().to_vec()
            };
            npy::parse(&file)?;
        }
        8 => {
            let options = read_options(&mut input);
            let mut arrays = if generated {
                comma_segment(&mut input)
            } else {
                HashMap::new()
            };
            if edit {
                edit_arrays(&mut arrays, input.rest());
            }
            comma::segment_from(
                "fuzz".into(),
                |parts| {
                    arrays
                        .get(&parts.join("/"))
                        .cloned()
                        .ok_or_else(|| DataError::Config("missing".into()))
                },
                &options,
            )
            .map_err(refused)?;
        }
        _ => {
            let wanted: &[&str] = match input.byte().unwrap_or(0) % 4 {
                0 => &["C1"],
                1 => &["C1", "C5"],
                2 => &["P2", "C1", "C5"],
                // Asking for nothing is refused, rightly; it is here for the
                // fuzzer, and there is nothing unedited to check.
                _ if !edit => return Ok(()),
                _ => &[],
            };
            let text = contents(input, rinex_file);
            rinex::parse_base(Cursor::new(text), wanted).map_err(|e| e.to_string())?;
        }
    }
    Ok(())
}

/// A GPS week, any `u32` at all: the command line takes it from a file.
fn week(input: &mut Input<'_>) -> u32 {
    let mut raw = [0; 4];
    for slot in &mut raw {
        *slot = input.byte().unwrap_or(0);
    }
    // Mostly a plausible week, so that the reader is reached with one.
    if raw[3] < 0xf0 {
        2000 + u32::from(raw[0])
    } else {
        u32::from_le_bytes(raw)
    }
}

/// The text a reader is given: the input itself, or a generated file edited by
/// the rest of the input.
fn contents(
    mut input: Input<'_>,
    generated: bool,
    edit: bool,
    make: fn(&mut Input<'_>) -> String,
) -> Vec<u8> {
    if generated {
        let file = make(&mut input).into_bytes();
        if edit {
            edited(file, input.rest())
        } else {
            file
        }
    } else {
        input.rest().to_vec()
    }
}

/// `file` after the edits `edits` describes, four bytes each: a position, an
/// operation, and its argument.
fn edited(mut file: Vec<u8>, edits: &[u8]) -> Vec<u8> {
    for edit in edits.as_chunks::<4>().0.iter().take(64) {
        let position = usize::from(u16::from_le_bytes([edit[0], edit[1]])) % (file.len() + 1);
        let argument = edit[3];
        match edit[2] % 4 {
            0 if position < file.len() => {
                file.remove(position);
            }
            1 => file.insert(position, argument),
            2 if position < file.len() => file[position] = argument,
            3 => {
                // Replace the number around `position` with a token, so that a
                // field holds NaN, an infinity, or something that overflows.
                let numeric = |b: u8| b.is_ascii_digit() || b".eE+-".contains(&b);
                let mut start = position.min(file.len());
                while start > 0 && numeric(file[start - 1]) {
                    start -= 1;
                }
                let mut end = position.min(file.len());
                while end < file.len() && numeric(file[end]) {
                    end += 1;
                }
                let token = TOKENS[usize::from(argument) % TOKENS.len()];
                file.splice(start..end, token.bytes());
            }
            _ => {}
        }
    }
    file
}

// ---- KF-GINS ----

fn kfgins_imu(input: &mut Input<'_>) -> String {
    let rows = input.count(1, 40);
    let mut text = String::from("# tow dtheta dvel\n");
    let mut tow = input.value(300_000.0, 200_000.0);
    for _ in 0..rows {
        tow += input.value(0.005, 0.004);
        text += &format!(
            "{tow:.6} {:e} {:e} {:e} {:e} {:e} {:e}\n",
            input.value(0.0, 1e-3),
            input.value(0.0, 1e-3),
            input.value(0.0, 1e-3),
            input.value(0.0, 0.05),
            input.value(0.0, 0.05),
            input.value(-0.049, 0.05),
        );
    }
    text
}

fn kfgins_gnss(input: &mut Input<'_>) -> String {
    let rows = input.count(1, 20);
    let mut text = String::new();
    let mut tow = input.value(300_000.0, 200_000.0);
    for _ in 0..rows {
        tow += 1.0;
        text += &format!(
            "{tow:.3} {:.9} {:.9} {:.3} {:.3} {:.3} {:.3}\n",
            input.value(30.0, 60.0),
            input.value(114.0, 60.0),
            input.value(20.0, 100.0),
            input.value(1.0, 0.9),
            input.value(1.0, 0.9),
            input.value(2.0, 1.9),
        );
    }
    text
}

fn kfgins_nav(input: &mut Input<'_>) -> String {
    let rows = input.count(1, 20);
    let mut text = String::new();
    let mut tow = input.value(300_000.0, 200_000.0);
    for _ in 0..rows {
        tow += 0.005;
        text += &format!(
            "2017 {tow:.3} {:.9} {:.9} {:.3} {:.3} {:.3} {:.3} {:.3} {:.3} {:.3}\n",
            input.value(30.0, 60.0),
            input.value(114.0, 60.0),
            input.value(20.0, 100.0),
            input.value(0.0, 20.0),
            input.value(0.0, 20.0),
            input.value(0.0, 1.0),
            input.value(0.0, 10.0),
            input.value(0.0, 10.0),
            input.value(0.0, 180.0),
        );
    }
    text
}

fn kfgins_config(input: &mut Input<'_>) -> String {
    let list = |input: &mut Input<'_>, center: f64| {
        format!(
            "[{}, {}, {}]",
            input.value(center, center.abs().max(1.0)),
            input.value(center, center.abs().max(1.0)),
            input.value(center, center.abs().max(1.0)),
        )
    };
    let mut text = String::new();
    for (key, center) in [
        ("initpos", 30.0),
        ("initvel", 0.0),
        ("initatt", 0.0),
        ("initposstd", 0.05),
        ("initvelstd", 0.05),
        ("initattstd", 0.05),
        ("antlever", 0.5),
    ] {
        text += &format!("{key}: {}\n", list(input, center));
    }
    text += "imunoise:\n";
    for (key, center) in [
        ("arw", 0.003),
        ("vrw", 0.03),
        ("gbstd", 0.027),
        ("abstd", 15.0),
        ("gsstd", 300.0),
        ("asstd", 300.0),
    ] {
        text += &format!("  {key}: {}\n", list(input, center));
    }
    text += &format!("  corrtime: {}\n", input.value(1.0, 1.0));
    text += &format!("starttime: {}\n", input.value(456_300.0, 1000.0));
    text += &format!("endtime: {}\n", input.value(459_000.0, 1000.0));
    text += &format!("imudatarate: {}\n", input.value(200.0, 199.0));
    text
}

// ---- Google Smartphone Decimeter Challenge ----

fn gsdc_imu(input: &mut Input<'_>) -> String {
    let rows = input.count(2, 40);
    let mut text = String::from(
        "MessageType,utcTimeMillis,elapsedRealtimeNanos,MeasurementX,MeasurementY,\
         MeasurementZ,BiasX,BiasY,BiasZ\n",
    );
    let mut elapsed = input.value(5.0e12, 4.0e12);
    let utc = 1.68e12 + input.value(0.0, 1.0e9);
    for _ in 0..rows {
        elapsed += input.value(1.0e7, 9.0e6);
        let millis = utc + elapsed * 1.0e-6;
        for (kind, center) in [("UncalGyro", 0.0), ("UncalAccel", 9.8)] {
            text += &format!(
                "{kind},{millis:.0},{elapsed:.0},{},{},{},{},{},{}\n",
                input.value(0.0, 1.0),
                input.value(0.0, 1.0),
                input.value(center, 1.0),
                input.value(0.0, 0.01),
                input.value(0.0, 0.01),
                input.value(0.0, 0.01),
            );
        }
    }
    text
}

/// Epochs of satellites whose pseudoranges agree with one receiver position, so
/// that the solvers behind the reader run rather than give up at once.
fn gsdc_gnss(input: &mut Input<'_>) -> String {
    const ORBIT: f64 = 26_560_000.0;
    let epochs = input.count(1, 5);
    let satellites = input.count(4, 9);
    let receiver = Lla::from_degrees(input.value(37.4, 40.0), input.value(-122.0, 50.0), 10.0);
    let truth = receiver.to_ecef();
    let (lat, lon) = (receiver.lat, receiver.lon);
    let radius = (truth.x * truth.x + truth.y * truth.y + truth.z * truth.z).sqrt();
    let mut text = String::from(
        "utcTimeMillis,WlsPositionXEcefMeters,WlsPositionYEcefMeters,\
         WlsPositionZEcefMeters,RawPseudorangeMeters,SvClockBiasMeters,\
         IonosphericDelayMeters,TroposphericDelayMeters,FullInterSignalBiasNanos,\
         SvElevationDegrees,ConstellationType,State,Svid,CarrierFrequencyHz,\
         SvPositionXEcefMeters,SvPositionYEcefMeters,SvPositionZEcefMeters,\
         SvVelocityXEcefMetersPerSecond,SvVelocityYEcefMetersPerSecond,\
         SvVelocityZEcefMetersPerSecond,AccumulatedDeltaRangeMeters,\
         AccumulatedDeltaRangeState,PseudorangeRateMetersPerSecond,\
         SvClockDriftMetersPerSecond,PseudorangeRateUncertaintyMetersPerSecond\n",
    );
    let start = 1.68e12 + input.value(0.0, 1.0e9);
    for epoch in 0..epochs {
        let millis = start + 1000.0 * epoch as f64;
        for i in 0..satellites {
            let el = (15.0 + 8.0 * i as f64).to_radians();
            let az = (137.508 * i as f64).to_radians();
            let range =
                -radius * el.sin() + (ORBIT * ORBIT - radius * radius * el.cos().powi(2)).sqrt();
            let (e, n, u) = (
                range * el.cos() * az.sin(),
                range * el.cos() * az.cos(),
                range * el.sin(),
            );
            let (sla, cla) = lat.sin_cos();
            let (slo, clo) = lon.sin_cos();
            let sat = [
                truth.x - slo * e - sla * clo * n + cla * clo * u,
                truth.y + clo * e - sla * slo * n + cla * slo * u,
                truth.z + cla * n + sla * u,
            ];
            let constellation = [1, 3, 6][i % 3];
            let frequency = if i % 4 == 3 { 1_176.45e6 } else { 1_575.42e6 };
            text += &format!(
                "{millis:.0},{:.3},{:.3},{:.3},{:.3},-12.0,3.0,7.0,4.0,{:.3},{constellation},\
                 {},{},{frequency},{:.3},{:.3},{:.3},{},{},{},{:.3},{},{},{},{}\n",
                truth.x + 30.0,
                truth.y - 20.0,
                truth.z + 40.0,
                range + input.value(0.0, 30.0),
                el.to_degrees(),
                [0x4009, 0x4009, 0x1, 0x8][usize::from(input.byte().unwrap_or(0)) % 4],
                3 + i,
                sat[0],
                sat[1],
                sat[2],
                input.value(0.0, 3000.0),
                input.value(0.0, 3000.0),
                input.value(0.0, 3000.0),
                range + 0.19 * epoch as f64 * input.value(1.0, 1.0),
                [1, 1, 3, 5][usize::from(input.byte().unwrap_or(0)) % 4],
                input.value(0.0, 800.0),
                input.value(0.0, 1.0),
                input.value(0.2, 0.19),
            );
        }
    }
    text
}

fn gnss_options(input: &mut Input<'_>) -> GnssOptions {
    let choice = input.byte().unwrap_or(0);
    let mut options = GnssOptions {
        sigma: drifters_core::math::Vec3::splat(input.value(3.0, 2.9)),
        velocity: match choice % 3 {
            0 => VelocitySource::None,
            1 => VelocitySource::Doppler,
            _ => VelocitySource::Carrier(tdcp::Settings::default()),
        },
        position: if choice & 0x08 == 0 {
            PositionSource::File
        } else {
            PositionSource::Solve(wls::Settings::default())
        },
        max_satellites: (choice & 0x10 != 0).then(|| usize::from(choice >> 5) + 3),
        ..GnssOptions::default()
    };
    if choice & 0x04 != 0 {
        // A base station that saw a few of the same satellites, so that a
        // differential correction is attempted.
        let epochs = (0..input.count(1, 4))
            .map(|k| rinex::BaseEpoch {
                tow: 345_600.0 + k as f64 + input.value(0.0, 2.0),
                ranges: (0..input.count(0, 6))
                    .map(|i| rinex::BaseRange {
                        constellation: [1, 3, 6][i % 3],
                        svid: 3 + i as u16,
                        band: 1,
                        pseudorange: input.value(2.2e7, 3.0e6),
                    })
                    .collect(),
            })
            .collect();
        let base = rinex::Base {
            name: "BASE".into(),
            position: [-2_703_115.0, -4_291_768.0, 3_854_248.0],
            epochs,
        };
        options.base = Some((base, differential::Settings::default()));
    }
    options
}

fn gsdc_truth(input: &mut Input<'_>) -> String {
    let rows = input.count(2, 30);
    let mut text = String::from(
        "MessageType,UnixTimeMillis,LatitudeDegrees,LongitudeDegrees,AltitudeMeters\n",
    );
    let mut millis = 1.68e12 + input.value(0.0, 1.0e9);
    for _ in 0..rows {
        millis += input.value(1000.0, 999.0);
        text += &format!(
            "Fix,{millis:.0},{:.9},{:.9},{:.3}\n",
            input.value(37.4, 40.0),
            input.value(-122.0, 50.0),
            input.value(10.0, 100.0),
        );
    }
    text
}

// ---- NumPy arrays and comma2k19 ----

fn npy_file(input: &mut Input<'_>) -> Vec<u8> {
    let rows = input.count(0, 6);
    // Rows of no columns are refused, so a valid file has at least one.
    let cols = input.count(1, 4);
    let flags = input.byte().unwrap_or(0);
    let fortran = if flags & 1 == 0 { "False" } else { "True" };
    let shape = match (flags >> 1) % 3 {
        0 => format!("({rows},)"),
        1 => format!("({rows}, {cols})"),
        _ => "()".into(),
    };
    let count = match (flags >> 1) % 3 {
        0 => rows,
        1 => rows * cols,
        _ => 1,
    };
    let header = format!("{{'descr': '<f8', 'fortran_order': {fortran}, 'shape': {shape}, }}");
    let mut file = b"\x93NUMPY".to_vec();
    if flags & 0x40 == 0 {
        file.extend([1, 0]);
        file.extend((header.len() as u16).to_le_bytes());
    } else {
        file.extend([2, 0]);
        file.extend((header.len() as u32).to_le_bytes());
    }
    file.extend(header.bytes());
    for _ in 0..count {
        file.extend(input.value(0.0, 100.0).to_le_bytes());
    }
    file
}

fn read_options(input: &mut Input<'_>) -> comma::ReadOptions {
    let mut options = comma::ReadOptions::default();
    let flags = input.byte().unwrap_or(0);
    options.uncalibrated_gyro = flags & 1 != 0;
    if flags & 2 != 0 {
        options.latency = SPECIAL[usize::from(flags >> 2) % SPECIAL.len()];
    }
    options.mount = (input.value(0.0, 0.2), input.value(0.0, 0.2));
    options
}

fn array(rows: usize, cols: usize, mut value: impl FnMut(usize, usize) -> f64) -> npy::Array {
    let mut data = Vec::with_capacity(rows * cols);
    for i in 0..rows {
        for j in 0..cols {
            data.push(value(i, j));
        }
    }
    npy::Array { rows, cols, data }
}

/// A segment's arrays, consistent with one another: frames tied to GPS time by
/// a constant offset, an IMU stream, and receiver fixes.
fn comma_segment(input: &mut Input<'_>) -> HashMap<String, npy::Array> {
    let frames = input.count(2, 21);
    let samples = input.count(2, 81);
    let fixes = input.count(0, 10);
    let boot = input.value(100.0, 90.0);
    let tow = input.value(300_000.0, 200_000.0);
    let origin = Lla::from_degrees(37.4, -122.1, 10.0).to_ecef();
    let mut arrays = HashMap::new();
    let mut put = |path: &str, a: npy::Array| {
        arrays.insert(path.to_string(), a);
    };
    put(
        "global_pose/frame_times",
        array(frames, 1, |i, _| boot + 0.05 * i as f64),
    );
    put(
        "global_pose/frame_gps_times",
        array(frames, 2, |i, j| {
            if j == 0 {
                2000.0
            } else {
                tow + 0.05 * i as f64
            }
        }),
    );
    put(
        "global_pose/frame_positions",
        array(frames, 3, |i, j| {
            [origin.x, origin.y, origin.z][j] + 0.5 * i as f64
        }),
    );
    put(
        "global_pose/frame_orientations",
        array(frames, 4, |_, j| if j == 0 { 1.0 } else { 0.0 }),
    );
    let imu_time = |i: usize, _: usize| boot + 0.01 * i as f64;
    for gyro in ["gyro", "gyro_uncalibrated"] {
        put(
            &format!("processed_log/IMU/{gyro}/t"),
            array(samples, 1, imu_time),
        );
        put(
            &format!("processed_log/IMU/{gyro}/value"),
            array(samples, 3, |_, _| 0.001),
        );
    }
    put(
        "processed_log/IMU/accelerometer/t",
        array(samples, 1, imu_time),
    );
    put(
        "processed_log/IMU/accelerometer/value",
        array(samples, 3, |_, j| if j == 2 { -9.8 } else { 0.0 }),
    );
    put(
        "processed_log/GNSS/live_gnss_ublox/t",
        array(fixes, 1, |i, _| boot + 0.1 * i as f64),
    );
    put(
        "processed_log/GNSS/live_gnss_ublox/value",
        array(fixes, 6, |_, j| [37.4, -122.1, 5.0, 0.0, 10.0, 90.0][j]),
    );
    put("processed_log/CAN/speed/t", array(samples, 1, imu_time));
    put(
        "processed_log/CAN/speed/value",
        array(samples, 1, |_, _| 5.0),
    );
    arrays
}

/// Damage arrays, three bytes per edit: which array, what to do, and how much.
fn edit_arrays(arrays: &mut HashMap<String, npy::Array>, edits: &[u8]) {
    let mut names: Vec<String> = arrays.keys().cloned().collect();
    names.sort();
    if names.is_empty() {
        return;
    }
    for edit in edits.as_chunks::<3>().0.iter().take(32) {
        let name = &names[usize::from(edit[0]) % names.len()];
        let argument = usize::from(edit[2]);
        let Some(a) = arrays.get_mut(name) else {
            continue;
        };
        match edit[1] % 4 {
            // Fewer rows, as a file cut short would have.
            0 => {
                a.rows = argument % (a.rows + 1);
                a.data.truncate(a.rows * a.cols);
            }
            // More rows than its siblings.
            1 => {
                let extra = 1 + argument % 4;
                let row = a.data[a.data.len().saturating_sub(a.cols)..].to_vec();
                for _ in 0..extra {
                    if row.len() == a.cols {
                        a.data.extend(&row);
                    } else {
                        a.data.extend(std::iter::repeat_n(0.0, a.cols));
                    }
                }
                a.rows += extra;
            }
            // One value replaced by one arithmetic dislikes.
            2 if !a.data.is_empty() => {
                let at = argument % a.data.len();
                a.data[at] = SPECIAL[(argument / 7) % SPECIAL.len()];
            }
            // The file missing altogether.
            _ => {
                arrays.remove(name);
            }
        }
    }
}

// ---- RINEX ----

fn rinex_file(input: &mut Input<'_>) -> String {
    // At least five, so that every type a caller asks for below is listed.
    let types = input.count(5, 12);
    let names = [
        "L1", "L2", "C1", "P2", "C5", "S1", "D1", "C2", "L5", "S2", "C7", "L7",
    ];
    let mut text = String::from(
        "     2.11           OBSERVATION DATA    M (MIXED)           RINEX VERSION / TYPE\n\
         SLAC                                                        MARKER NAME\n\
         \x20-2703115.2660 -4291768.3440  3854247.9550                  APPROX POSITION XYZ\n",
    );
    // Nine types to a record, as the format has it.
    for (record, chunk) in names[..types].chunks(9).enumerate() {
        let count = if record == 0 {
            format!("{types:6}")
        } else {
            " ".repeat(6)
        };
        let listed: String = chunk.iter().map(|t| format!("{t:>6}")).collect();
        text += &format!("{count}{listed:<54}# / TYPES OF OBSERV\n");
    }
    text += "                                                            END OF HEADER\n";
    let epochs = input.count(1, 4);
    for epoch in 0..epochs {
        let satellites = input.count(1, 14);
        let mut line = format!(
            " 23  5 19  0  0{:11.7}  0{satellites:3}",
            30.0 * epoch as f64
        );
        let mut listed = 0;
        for i in 0..satellites {
            if listed == 12 {
                text += &line;
                text += "\n";
                line = " ".repeat(32);
                listed = 0;
            }
            let system = ["G", "R", "E", "J", "C", "S"][usize::from(input.byte().unwrap_or(0)) % 6];
            line += &format!("{system}{:02}", 1 + i);
            listed += 1;
        }
        text += &line;
        text += "\n";
        for _ in 0..satellites {
            for line in 0..types.div_ceil(5) {
                let on_line = (types - 5 * line).min(5);
                let mut fields = String::new();
                for _ in 0..on_line {
                    fields += &format!("{:14.3}  ", input.value(2.2e7, 3.0e6));
                }
                text += fields.trim_end();
                text += "\n";
            }
        }
    }
    text
}
