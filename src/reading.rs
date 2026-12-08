use crate::quat::Quat;


#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum SensorKind {
    Temperature = 1,
    Pressure = 2,
    Vibration = 3,
}

impl SensorKind {
    pub const fn from_code(code: u8) -> Option<Self> {
        match code {
            1 => Some(Self::Temperature),
            2 => Some(Self::Pressure),
            3 => Some(Self::Vibration),
            _ => None,
        }
    }

    pub const fn as_code(self) -> u8 {
        self as u8
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PreciseReading {
    pub kind: SensorKind,
    pub value: f32,
}

impl PreciseReading {
    pub const fn new(kind: SensorKind, value: f32) -> Self {
        Self { kind, value }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ThresholdError {
    NonMonotonic,
    NonFiniteOrNegativeMargin,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BandThresholds {
    pub low_to_mid: f32,
    pub mid_to_high: f32,
    pub high_to_crit: f32,
}

impl BandThresholds {
    pub fn try_new(
        low_to_mid: f32,
        mid_to_high: f32,
        high_to_crit: f32,
    ) -> Result<Self, ThresholdError> {
        if !(low_to_mid.is_finite() && mid_to_high.is_finite() && high_to_crit.is_finite()) {
            return Err(ThresholdError::NonFiniteOrNegativeMargin);
        }
        if !(low_to_mid < mid_to_high && mid_to_high < high_to_crit) {
            return Err(ThresholdError::NonMonotonic);
        }
        Ok(Self {
            low_to_mid,
            mid_to_high,
            high_to_crit,
        })
    }

    pub fn classify(&self, value: f32) -> Quat {
        if value < self.low_to_mid {
            Quat::Q00
        } else if value < self.mid_to_high {
            Quat::Q01
        } else if value < self.high_to_crit {
            Quat::Q10
        } else {
            Quat::Q11
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HysteresisBand {
    pub bands: BandThresholds,
    pub margin: f32,
    pub current: Quat,
}

impl HysteresisBand {
    pub fn try_new(
        bands: BandThresholds,
        margin: f32,
        initial: Quat,
    ) -> Result<Self, ThresholdError> {
        if !margin.is_finite() || margin < 0.0 {
            return Err(ThresholdError::NonFiniteOrNegativeMargin);
        }
        Ok(Self {
            bands,
            margin,
            current: initial,
        })
    }

    pub fn update(&mut self, value: f32) -> Quat {
        let m = self.margin;
        let next = match self.current {
            Quat::Q00 => {
                if value >= self.bands.high_to_crit + m {
                    Quat::Q11
                } else if value >= self.bands.mid_to_high + m {
                    Quat::Q10
                } else if value >= self.bands.low_to_mid + m {
                    Quat::Q01
                } else {
                    Quat::Q00
                }
            }
            Quat::Q01 => {
                if value < self.bands.low_to_mid - m {
                    Quat::Q00
                } else if value >= self.bands.high_to_crit + m {
                    Quat::Q11
                } else if value >= self.bands.mid_to_high + m {
                    Quat::Q10
                } else {
                    Quat::Q01
                }
            }
            Quat::Q10 => {
                if value < self.bands.low_to_mid - m {
                    Quat::Q00
                } else if value < self.bands.mid_to_high - m {
                    Quat::Q01
                } else if value >= self.bands.high_to_crit + m {
                    Quat::Q11
                } else {
                    Quat::Q10
                }
            }
            Quat::Q11 => {
                if value < self.bands.low_to_mid - m {
                    Quat::Q00
                } else if value < self.bands.mid_to_high - m {
                    Quat::Q01
                } else if value < self.bands.high_to_crit - m {
                    Quat::Q10
                } else {
                    Quat::Q11
                }
            }
        };

        self.current = next;
        next
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SensorThresholds {
    pub temperature: BandThresholds,
    pub pressure: BandThresholds,
    pub vibration: BandThresholds,
}

impl SensorThresholds {
    pub const fn new(
        temperature: BandThresholds,
        pressure: BandThresholds,
        vibration: BandThresholds,
    ) -> Self {
        Self {
            temperature,
            pressure,
            vibration,
        }
    }
}

impl Default for SensorThresholds {
    fn default() -> Self {
        Self {
            temperature: BandThresholds {
                low_to_mid: 0.0,
                mid_to_high: 30.0,
                high_to_crit: 75.0,
            },
            pressure: BandThresholds {
                low_to_mid: 1.0,
                mid_to_high: 5.0,
                high_to_crit: 10.0,
            },
            vibration: BandThresholds {
                low_to_mid: 0.5,
                mid_to_high: 2.0,
                high_to_crit: 5.0,
            },
        }
    }
}

pub trait ClassifyQuat {
    fn classify_with(&self, thresholds: &SensorThresholds) -> Quat;
}

impl ClassifyQuat for PreciseReading {
    fn classify_with(&self, thresholds: &SensorThresholds) -> Quat {
        match self.kind {
            SensorKind::Temperature => thresholds.temperature.classify(self.value),
            SensorKind::Pressure => thresholds.pressure.classify(self.value),
            SensorKind::Vibration => thresholds.vibration.classify(self.value),
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct PreciseSampleRing<const CAP: usize> {
    items: [PreciseReading; CAP],
    head: usize,
    len: usize,
}

impl<const CAP: usize> Default for PreciseSampleRing<CAP> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const CAP: usize> PreciseSampleRing<CAP> {
    pub const fn new() -> Self {
        Self {
            items: [PreciseReading::new(SensorKind::Temperature, 0.0); CAP],
            head: 0,
            len: 0,
        }
    }

    pub const fn capacity(&self) -> usize {
        CAP
    }

    pub const fn len(&self) -> usize {
        self.len
    }

    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    pub fn push_overwrite(&mut self, reading: PreciseReading) {
        if CAP == 0 {
            return;
        }
        self.items[self.head] = reading;
        self.head = (self.head + 1) % CAP;
        if self.len < CAP {
            self.len += 1;
        }
    }

    pub fn latest(&self) -> Option<PreciseReading> {
        if self.len == 0 || CAP == 0 {
            return None;
        }
        let idx = if self.head == 0 { CAP - 1 } else { self.head - 1 };
        Some(self.items[idx])
    }

    pub fn clear(&mut self) {
        self.head = 0;
        self.len = 0;
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AnomalyKind {
    NonFiniteValue,
    SuddenSpike,
    RapidTrend,
    StuckSensor,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AnomalyDetector {
    pub kind: SensorKind,
    pub max_step_delta: f32,
    pub max_rate_per_sec: f32,
    pub stuck_epsilon: f32,
    pub stuck_samples_limit: u16,
    last_value: Option<f32>,
    last_timestamp_ms: Option<u32>,
    unchanged_count: u16,
}

impl AnomalyDetector {
    pub const fn new(
        kind: SensorKind,
        max_step_delta: f32,
        max_rate_per_sec: f32,
        stuck_epsilon: f32,
        stuck_samples_limit: u16,
    ) -> Self {
        Self {
            kind,
            max_step_delta,
            max_rate_per_sec,
            stuck_epsilon,
            stuck_samples_limit,
            last_value: None,
            last_timestamp_ms: None,
            unchanged_count: 0,
        }
    }

    /// Evaluates a reading at `timestamp_ms` and returns detected anomalies (up to 3 flags in a small array).
    /// Also returns computed rate of change (`units/sec`) when a previous timestamp is available.
    pub fn observe(
        &mut self,
        reading: PreciseReading,
        timestamp_ms: u32,
        flags_out: &mut [AnomalyKind; 3],
    ) -> (usize, Option<f32>) {
        let mut count = 0usize;

        if reading.kind != self.kind {
            return (0, None);
        }

        if !reading.value.is_finite() {
            flags_out[count] = AnomalyKind::NonFiniteValue;
            return (1, None);
        }

        let mut rate_per_sec: Option<f32> = None;

        if let (Some(prev_val), Some(prev_ts)) = (self.last_value, self.last_timestamp_ms) {
            let delta = reading.value - prev_val;
            let abs_delta = if delta < 0.0 { -delta } else { delta };

            if abs_delta <= self.stuck_epsilon {
                self.unchanged_count = self.unchanged_count.saturating_add(1);
                if self.stuck_samples_limit > 0 && self.unchanged_count >= self.stuck_samples_limit {
                    flags_out[count] = AnomalyKind::StuckSensor;
                    count += 1;
                }
            } else {
                self.unchanged_count = 0;
            }

            if self.max_step_delta > 0.0 && abs_delta > self.max_step_delta && count < 3 {
                flags_out[count] = AnomalyKind::SuddenSpike;
                count += 1;
            }

            let dt_ms = timestamp_ms.wrapping_sub(prev_ts);
            if dt_ms > 0 {
                let dt_sec = (dt_ms as f32) / 1000.0;
                let rate = delta / dt_sec;
                rate_per_sec = Some(rate);

                let abs_rate = if rate < 0.0 { -rate } else { rate };
                if self.max_rate_per_sec > 0.0 && abs_rate > self.max_rate_per_sec && count < 3 {
                    flags_out[count] = AnomalyKind::RapidTrend;
                    count += 1;
                }
            }
        }

        self.last_value = Some(reading.value);
        self.last_timestamp_ms = Some(timestamp_ms);

        (count, rate_per_sec)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SystemAlertLevel {
    Normal,
    Elevated,
    Warning,
    Critical,
}

/// Combined multi-sensor state logic over quaternary band states (`Q00..Q11`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CombinedSystemState {
    pub temperature_quat: Quat,
    pub pressure_quat: Quat,
    pub vibration_quat: Quat,
}

impl CombinedSystemState {
    pub const fn new() -> Self {
        Self {
            temperature_quat: Quat::Q00,
            pressure_quat: Quat::Q00,
            vibration_quat: Quat::Q00,
        }
    }

    pub fn update_reading(&mut self, reading: PreciseReading, thresholds: &crate::reading::SensorThresholds) {
        match reading.kind {
            SensorKind::Temperature => {
                self.temperature_quat = thresholds.temperature.classify(reading.value);
            }
            SensorKind::Pressure => {
                self.pressure_quat = thresholds.pressure.classify(reading.value);
            }
            SensorKind::Vibration => {
                self.vibration_quat = thresholds.vibration.classify(reading.value);
            }
        }
    }

    /// Evaluates combined risk across temperature, pressure, and vibration quaternary states:
    /// - `Critical`: any sensor is `Q11`, OR both temperature and vibration are at least `Q10`,
    ///   OR pressure is `Q10` while temperature or vibration is `Q10`.
    /// - `Warning`: any sensor is `Q10`, OR at least two sensors are `Q01`.
    /// - `Elevated`: exactly one sensor is `Q01` (others `Q00`).
    /// - `Normal`: all sensors are `Q00`.
    pub fn alert_level(&self) -> SystemAlertLevel {
        let t = self.temperature_quat.as_bits() & 0b11;
        let p = self.pressure_quat.as_bits() & 0b11;
        let v = self.vibration_quat.as_bits() & 0b11;

        if t == 3 || p == 3 || v == 3 {
            return SystemAlertLevel::Critical;
        }
        if (t >= 2 && v >= 2) || (p >= 2 && (t >= 2 || v >= 2)) {
            return SystemAlertLevel::Critical;
        }
        if t >= 2 || p >= 2 || v >= 2 {
            return SystemAlertLevel::Warning;
        }

        let q01_count = (t == 1) as u8 + (p == 1) as u8 + (v == 1) as u8;
        if q01_count >= 2 {
            SystemAlertLevel::Warning
        } else if q01_count == 1 {
            SystemAlertLevel::Elevated
        } else {
            SystemAlertLevel::Normal
        }
    }
}

impl Default for CombinedSystemState {
    fn default() -> Self {
        Self::new()
    }
}