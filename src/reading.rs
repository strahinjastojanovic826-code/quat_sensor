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