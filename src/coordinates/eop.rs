//! Earth Orientation Parameters (EOP) from CelesTrak.
//!
//! A snapshot of `EOP-All.csv` is embedded at compile time (see `build.rs`); a fresh copy can
//! also be downloaded at runtime with [`EopTable::download`].

use hifitime::Epoch;
use std::collections::BTreeMap;
use std::sync::LazyLock;
use std::time::Duration;

const CELESTRAK_URL: &str = "https://celestrak.org/SpaceData/EOP-All.csv";
const EMBEDDED_CSV: &[u8] = include_bytes!(concat!(env!("OUT_DIR"), "/eop_cache.csv"));

static EMBEDDED_TABLE: LazyLock<Option<EopTable>> =
    LazyLock::new(|| EopTable::from_csv(EMBEDDED_CSV).ok());

/// Errors from loading or querying EOP data.
#[derive(Debug, thiserror::Error)]
pub enum EopError {
    #[error("failed to download EOP data: {0}")]
    Download(#[from] reqwest::Error),
    #[error("failed to parse EOP CSV: {0}")]
    Csv(#[from] csv::Error),
    #[error("EOP CSV is missing column `{0}`")]
    MissingColumn(&'static str),
    #[error("invalid value `{value}` in column `{column}`")]
    InvalidValue { column: &'static str, value: String },
    #[error("invalid date `{0}` in EOP CSV")]
    InvalidDate(String),
    #[error("no EOP data available")]
    Empty,
}

/// Earth orientation parameters for one instant.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EopData {
    /// Polar motion x \[arcsec\].
    pub x_pole: f64,
    /// Polar motion y \[arcsec\].
    pub y_pole: f64,
    /// UT1 − UTC \[s\].
    pub ut1_utc: f64,
    /// Excess length of day \[s\].
    pub lod: f64,
    /// Nutation correction in longitude \[arcsec\].
    pub ddpsi: f64,
    /// Nutation correction in obliquity \[arcsec\].
    pub ddeps: f64,
}

impl Default for EopData {
    /// Representative values from early 2024, for use when no table is available.
    fn default() -> Self {
        Self {
            x_pole: 0.161_556,
            y_pole: 0.247_219,
            ut1_utc: -0.089_052_9,
            lod: 0.0017,
            ddpsi: -0.052,
            ddeps: -0.003,
        }
    }
}

impl EopData {
    /// Linear interpolation: `self` at `fraction = 0`, `other` at `fraction = 1`.
    #[must_use]
    pub fn lerp(&self, other: &Self, fraction: f64) -> Self {
        let mix = |a: f64, b: f64| a + (b - a) * fraction;
        Self {
            x_pole: mix(self.x_pole, other.x_pole),
            y_pole: mix(self.y_pole, other.y_pole),
            ut1_utc: mix(self.ut1_utc, other.ut1_utc),
            lod: mix(self.lod, other.lod),
            ddpsi: mix(self.ddpsi, other.ddpsi),
            ddeps: mix(self.ddeps, other.ddeps),
        }
    }
}

impl TryFrom<Epoch> for EopData {
    type Error = EopError;

    /// Looks `epoch` up in the table embedded at compile time.
    fn try_from(epoch: Epoch) -> Result<Self, Self::Error> {
        EopTable::embedded().ok_or(EopError::Empty)?.at(epoch)
    }
}

/// Daily EOP values keyed by Unix time (seconds).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct EopTable {
    entries: BTreeMap<i64, EopData>,
}

impl EopTable {
    /// The table embedded at compile time, or `None` if the build could not download one.
    pub fn embedded() -> Option<&'static Self> {
        EMBEDDED_TABLE.as_ref()
    }

    /// Downloads the latest table from CelesTrak.
    pub fn download() -> Result<Self, EopError> {
        let bytes = reqwest::blocking::Client::builder()
            .timeout(Duration::from_secs(30))
            .build()?
            .get(CELESTRAK_URL)
            .send()?
            .error_for_status()?
            .bytes()?;
        Self::from_csv(&bytes)
    }

    /// Parses CelesTrak's EOP CSV format. Columns are located by header name.
    pub fn from_csv(data: &[u8]) -> Result<Self, EopError> {
        let mut reader = csv::ReaderBuilder::new()
            .trim(csv::Trim::All)
            .from_reader(data);
        let headers = reader.headers()?.clone();
        let column = |name: &'static str| {
            headers
                .iter()
                .position(|h| h.eq_ignore_ascii_case(name))
                .ok_or(EopError::MissingColumn(name))
        };
        let date_col = column("DATE")?;
        let value_cols = [
            ("X", column("X")?),
            ("Y", column("Y")?),
            ("UT1-UTC", column("UT1-UTC")?),
            ("LOD", column("LOD")?),
            ("DPSI", column("DPSI")?),
            ("DEPS", column("DEPS")?),
        ];

        let mut entries = BTreeMap::new();
        for record in reader.records() {
            let record = record?;
            let date = record.get(date_col).unwrap_or_default();
            let epoch = Epoch::from_gregorian_str(date)
                .map_err(|_| EopError::InvalidDate(date.to_owned()))?;

            let mut values = [0.0; 6];
            for (value, (name, idx)) in values.iter_mut().zip(value_cols) {
                let raw = record.get(idx).unwrap_or_default();
                *value = raw.parse().map_err(|_| EopError::InvalidValue {
                    column: name,
                    value: raw.to_owned(),
                })?;
            }
            let [x_pole, y_pole, ut1_utc, lod, ddpsi, ddeps] = values;
            entries.insert(
                unix_seconds(epoch),
                EopData {
                    x_pole,
                    y_pole,
                    ut1_utc,
                    lod,
                    ddpsi,
                    ddeps,
                },
            );
        }

        if entries.is_empty() {
            return Err(EopError::Empty);
        }
        Ok(Self { entries })
    }

    pub fn len(&self) -> usize {
        self.entries.len()
    }

    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    /// EOP at `epoch`, linearly interpolated between the bracketing entries. Outside the
    /// table's range the nearest entry is returned.
    pub fn at(&self, epoch: Epoch) -> Result<EopData, EopError> {
        let t = unix_seconds(epoch);
        let before = self.entries.range(..=t).next_back();
        let after = self.entries.range(t..).next();
        match (before, after) {
            (Some((&t0, a)), Some((&t1, b))) if t1 > t0 => {
                Ok(a.lerp(b, (t - t0) as f64 / (t1 - t0) as f64))
            }
            (Some((_, eop)), _) | (None, Some((_, eop))) => Ok(*eop),
            (None, None) => Err(EopError::Empty),
        }
    }
}

fn unix_seconds(epoch: Epoch) -> i64 {
    epoch.to_unix_seconds().floor() as i64
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;

    const SAMPLE: &str = "\
DATE,MJD,X,Y,UT1-UTC,LOD,DPSI,DEPS,DX,DY,DAT,DATA_TYPE
2024-03-01,60370,0.100000,0.200000,-0.0800000,0.0010000,-0.100000,-0.010000,0.000300,0.000100,37,O
2024-03-02,60371,0.200000,0.400000,-0.0900000,0.0020000,-0.200000,-0.020000,0.000300,0.000100,37,O
";

    #[test]
    fn parses_by_header_name() {
        let table = EopTable::from_csv(SAMPLE.as_bytes()).unwrap();
        assert_eq!(table.len(), 2);
        let eop = table
            .at(Epoch::from_gregorian_utc_at_midnight(2024, 3, 1))
            .unwrap();
        assert_relative_eq!(eop.x_pole, 0.1);
        assert_relative_eq!(eop.ut1_utc, -0.08);
    }

    #[test]
    fn interpolates_between_days() {
        let table = EopTable::from_csv(SAMPLE.as_bytes()).unwrap();
        let eop = table
            .at(Epoch::from_gregorian_utc_hms(2024, 3, 1, 12, 0, 0))
            .unwrap();
        assert_relative_eq!(eop.x_pole, 0.15, epsilon = 1e-12);
        assert_relative_eq!(eop.y_pole, 0.30, epsilon = 1e-12);
    }

    #[test]
    fn clamps_outside_range() {
        let table = EopTable::from_csv(SAMPLE.as_bytes()).unwrap();
        let late = table
            .at(Epoch::from_gregorian_utc_at_midnight(2030, 1, 1))
            .unwrap();
        assert_relative_eq!(late.x_pole, 0.2);
    }

    #[test]
    fn missing_column_is_reported() {
        let err = EopTable::from_csv(b"DATE,MJD\n2024-03-01,60370\n").unwrap_err();
        assert!(matches!(err, EopError::MissingColumn("X")));
    }
}
