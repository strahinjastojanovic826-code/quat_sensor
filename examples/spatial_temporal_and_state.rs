use quat_sensor::quat::{pack_four, Quat, SpatialQuatPack, TemporalDeltaEncoder};
use quat_sensor::reading::{
    AnomalyDetector, AnomalyKind, CombinedSystemState, PreciseReading, SensorKind, SensorThresholds,
};

fn main() {
    println!("=== [EXAMPLE 2] Spatial/Temporal Quats, Anomalies & Combined State ===");

    // 1. Spatial 4-channel pack (ch0..ch3 in 1 byte)
    let spatial = SpatialQuatPack::from_channels(
        Quat::Q00, // ch0: normal
        Quat::Q01, // ch1: elevated
        Quat::Q10, // ch2: warning
        Quat::Q11, // ch3: critical
    );
    println!(
        "[spatial] packed 4 channels into 1 byte: 0x{:02X} (0b{:08b}) -> all={:?}, ch2={:?}",
        spatial.0,
        spatial.0,
        spatial.to_channels(),
        spatial.channel(2)
    );

    // 2. Temporal state delta encoding & reconstruction
    let mut delta_enc = TemporalDeltaEncoder::new(Quat::Q00);
    let trajectory = [Quat::Q00, Quat::Q01, Quat::Q10, Quat::Q01, Quat::Q01];
    let mut delta_codes = [Quat::Q00; 5];

    for (i, &target_state) in trajectory.iter().enumerate() {
        let prev = delta_enc.current_state();
        let code = delta_enc.encode_next(target_state);
        delta_codes[i] = code;
        println!(
            "[temporal::encode] step {}: {:?} -> {:?} encoded as delta={:?} ({:02b})",
            i,
            prev,
            target_state,
            code,
            code.as_bits()
        );
    }

    let packed_d0 = pack_four(delta_codes[0], delta_codes[1], delta_codes[2], delta_codes[3]);
    let packed_d1 = pack_four(delta_codes[4], Quat::Q00, Quat::Q00, Quat::Q00);
    let mut decoded_states = [Quat::Q00; 5];
    let decoded_len = TemporalDeltaEncoder::decode_deltas(
        Quat::Q00,
        &[packed_d0, packed_d1],
        trajectory.len(),
        &mut decoded_states,
    )
    .expect("delta decode should succeed");
    println!(
        "[temporal::decode] reconstructed {} states from packed deltas: {:?}",
        decoded_len,
        &decoded_states[..decoded_len]
    );

    // 3. Anomaly detection (spike, rapid trend, stuck sensor)
    let mut detector = AnomalyDetector::new(
        SensorKind::Temperature,
        15.0, // max_step_delta
        20.0, // max_rate_per_sec (deg/s)
        0.05, // stuck_epsilon
        3,    // stuck_samples_limit
    );

    let stream_samples: [(f32, u32); 6] = [
        (25.0, 1_000),
        (25.01, 2_000), // unchanged within epsilon (count=1)
        (25.02, 3_000), // unchanged within epsilon (count=2)
        (25.00, 4_000), // unchanged within epsilon (count=3 -> StuckSensor)
        (55.0, 4_500),  // +30.0 in 0.5s -> SuddenSpike + RapidTrend (60 deg/s)
        (55.0, 5_500),
    ];

    for (idx, (val, ts_ms)) in stream_samples.iter().enumerate() {
        let mut flags = [AnomalyKind::NonFiniteValue; 3];
        let reading = PreciseReading::new(SensorKind::Temperature, *val);
        let (flag_count, rate_per_sec) = detector.observe(reading, *ts_ms, &mut flags);
        println!(
            "[anomaly] sample {} @ {}ms: temp={:.2}C, rate={:?}/s, flags_count={}, flags={:?}",
            idx + 1,
            ts_ms,
            val,
            rate_per_sec,
            flag_count,
            &flags[..flag_count]
        );
    }

    // 4. Combined multi-sensor state logic
    let thresholds = SensorThresholds::default();
    let mut sys_state = CombinedSystemState::new();
    println!("[combined_state] initial alert level: {:?}", sys_state.alert_level());

    let multi_readings = [
        PreciseReading::new(SensorKind::Temperature, 38.0), // Q10
        PreciseReading::new(SensorKind::Pressure, 2.5),     // Q01
        PreciseReading::new(SensorKind::Vibration, 2.8),    // Q10
    ];

    for r in multi_readings {
        sys_state.update_reading(r, &thresholds);
        println!(
            "[combined_state] updated {:?} ({:.2}) -> T={:?}, P={:?}, V={:?}, alert={:?}",
            r.kind,
            r.value,
            sys_state.temperature_quat,
            sys_state.pressure_quat,
            sys_state.vibration_quat,
            sys_state.alert_level()
        );
    }
}