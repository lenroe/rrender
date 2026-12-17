#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Outputs(pub(crate) u32);

impl Outputs {
    pub const COLOR: Self = Self(1);
    pub const DEPTH: Self = Self(2);
    pub const DISTANCE: Self = Self(4);
    pub const NORMAL: Self = Self(8);
    pub const ALBEDO: Self = Self(16);
    pub const IDS: Self = Self(32);
    pub const SENSOR_DEPTH: Self = Self(256);
    pub const GROUND_TRUTH: Self =
        Self(Self::DEPTH.0 | Self::DISTANCE.0 | Self::NORMAL.0 | Self::ALBEDO.0 | Self::IDS.0 | Self::SENSOR_DEPTH.0);
    pub const ALL: Self = Self(Self::COLOR.0 | Self::GROUND_TRUTH.0);
    pub(crate) const AUX_ALBEDO: Self = Self(64);
    pub(crate) const AUX_NORMAL: Self = Self(128);

    pub fn contains(self, other: Self) -> bool {
        self.0 & other.0 == other.0
    }

    #[must_use]
    pub fn without(self, other: Self) -> Self {
        Self(self.0 & !other.0)
    }

    pub(crate) fn words_per_pixel(self) -> u64 {
        [
            (Self::COLOR, 4),
            (Self::DEPTH, 1),
            (Self::DISTANCE, 1),
            (Self::NORMAL, 3),
            (Self::ALBEDO, 3),
            (Self::IDS, 3),
            (Self::SENSOR_DEPTH, 1),
            (Self::AUX_ALBEDO, 3),
            (Self::AUX_NORMAL, 3),
        ]
        .iter()
        .filter(|(o, _)| self.contains(*o))
        .map(|(_, w)| w)
        .sum()
    }
}

impl std::ops::BitOr for Outputs {
    type Output = Self;
    fn bitor(self, rhs: Self) -> Self {
        Self(self.0 | rhs.0)
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct RenderSettings {
    pub samples_per_pixel: u32,
    pub samples_per_pass: u32,
    pub max_bounces: u32,
    pub clamp_indirect: f32,
    pub regularize: f32,
    pub seed: u32,
    pub show_environment: bool,
    pub show_lights: bool,
    pub outputs: Outputs,
    pub depth_through_transmissive: bool,
    pub denoise: bool,
    pub depth_sensor: Option<crate::sensor::DepthSensor>,
    pub multiscatter: bool,
}

impl RenderSettings {
    pub fn preview() -> Self {
        Self {
            samples_per_pixel: 4096,
            samples_per_pass: 1,
            max_bounces: 4,
            clamp_indirect: 10.0,
            regularize: 0.5,
            seed: 0,
            show_environment: true,
            show_lights: true,
            outputs: Outputs::ALL,
            depth_through_transmissive: false,
            denoise: false,
            depth_sensor: None,
            multiscatter: true,
        }
    }

    pub fn final_quality() -> Self {
        Self { samples_per_pixel: 512, samples_per_pass: 8, max_bounces: 16, clamp_indirect: 0.0, regularize: 0.0, ..Self::preview() }
    }

    pub fn ground_truth() -> Self {
        Self { samples_per_pixel: 0, outputs: Outputs::GROUND_TRUTH, ..Self::preview() }
    }

    #[must_use]
    pub fn outputs(mut self, outputs: Outputs) -> Self {
        self.outputs = outputs;
        self
    }

    #[must_use]
    pub fn spp(mut self, spp: u32) -> Self {
        self.samples_per_pixel = spp;
        self
    }

    #[must_use]
    pub fn bounces(mut self, n: u32) -> Self {
        self.max_bounces = n;
        self
    }

    #[must_use]
    pub fn seed(mut self, seed: u32) -> Self {
        self.seed = seed;
        self
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ViewMode {
    #[default]
    Beauty,
    Depth,
    Normal,
    Albedo,
    Instance,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn final_quality_is_unbiased_and_preview_keeps_its_interactive_aids() {
        let unbiased = RenderSettings::final_quality();
        assert_eq!((unbiased.clamp_indirect, unbiased.regularize), (0.0, 0.0));
        let preview = RenderSettings::preview();
        assert!(preview.clamp_indirect > 0.0 && preview.regularize > 0.0);
    }
}
