//! Motion detection on brightness maps ([`crate::jpeg_dc::LumaMapper`]),
//! independent of the hardware.
//!
//! Each map is averaged down to a fixed grid of [`GRID_W`] x [`GRID_H`]
//! cells, so the detector works the same at any frame size and small noise
//! averages out. A cell counts as changed when it differs from a slowly
//! adapting background by more than [`Config::threshold`]; motion is
//! reported when at least [`Config::min_changed_permille`] of the cells
//! changed in [`Config::min_frames`] frames in a row.
//!
//! - A change of the whole picture's brightness (auto exposure, a light
//!   switched on) is subtracted before comparing, so it isn't motion.
//! - The background follows the scene: quickly where nothing changed, slowly
//!   where something did, so an object that stops moving becomes part of the
//!   background after a while.

use crate::jpeg_dc::MapSize;

/// Grid columns.
pub const GRID_W: usize = 32;
/// Grid rows.
pub const GRID_H: usize = 24;
const CELLS: usize = GRID_W * GRID_H;
/// Background values are kept in 1/16 steps.
const FRAC: i32 = 16;

/// Detector settings.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Brightness difference (0-255) for a cell to count as changed.
    pub threshold: u8,
    /// Share of changed cells, in per mille, that counts as motion.
    pub min_changed_permille: u16,
    /// Frames after start (or a size change) used only to learn the
    /// background, while the camera's auto exposure settles. About 5 s at
    /// full frame rate by default.
    pub warm_up: u16,
    /// Consecutive frames over [`Config::min_changed_permille`] needed for
    /// motion, so a single odd frame (a damaged JPEG, a flash) is ignored.
    pub min_frames: u8,
    /// How slowly a change that stays becomes part of the background: its
    /// difference shrinks by 1/`fade` per frame. Lower it with the frame rate
    /// to keep the same time.
    pub fade: u8,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            threshold: 14,
            min_changed_permille: 15,
            warm_up: 150,
            min_frames: 3,
            fade: 64,
        }
    }
}

/// The result for one frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Motion {
    /// Cells that differ from the background.
    pub changed: u16,
    /// The same as a share of all cells, in per mille.
    pub permille: u16,
    /// `permille` reached [`Config::min_changed_permille`] in
    /// [`Config::min_frames`] frames in a row (never during the warm-up).
    pub detected: bool,
}

/// Compares frames with a learned background.
#[derive(Debug, Clone)]
pub struct MotionDetector {
    config: Config,
    background: [i32; CELLS],
    /// Map size the background was learned for.
    size: Option<MapSize>,
    frames: u32,
    /// Consecutive frames over the limit so far.
    streak: u8,
}

impl MotionDetector {
    /// A detector with `config` that still has to learn the background.
    #[must_use]
    pub const fn new(config: Config) -> Self {
        Self {
            config,
            background: [0; CELLS],
            size: None,
            frames: 0,
            streak: 0,
        }
    }

    /// The settings.
    #[must_use]
    pub fn config(&self) -> Config {
        self.config
    }

    /// Changes the settings; the background is kept.
    pub fn set_config(&mut self, config: Config) {
        self.config = config;
    }

    /// Forgets the background, e.g. after the camera moved.
    pub fn reset(&mut self) {
        self.size = None;
        self.frames = 0;
        self.streak = 0;
    }

    /// Feeds the brightness map of the next frame (`map[..size.len()]`).
    pub fn update(&mut self, map: &[u8], size: MapSize) -> Motion {
        let Some(grid) = to_grid(map, size) else {
            return Motion::default();
        };
        if self.size != Some(size) {
            // First frame, or another frame size: start learning again.
            for (bg, &g) in self.background.iter_mut().zip(&grid) {
                *bg = g * FRAC;
            }
            self.size = Some(size);
            self.frames = 1;
            self.streak = 0;
            return Motion::default();
        }
        self.frames = self.frames.saturating_add(1);

        // Overall brightness change, removed before comparing cells.
        let sum_now: i32 = grid.iter().sum();
        let sum_bg: i32 = self.background.iter().sum::<i32>() / FRAC;
        let offset = (sum_now - sum_bg) / CELLS as i32;

        let threshold = i32::from(self.config.threshold) * FRAC;
        let fade = i32::from(self.config.fade.max(1));
        let mut changed = 0u16;
        for (bg, &g) in self.background.iter_mut().zip(&grid) {
            let now = g * FRAC;
            let diff = now - offset * FRAC - *bg;
            if diff.abs() > threshold {
                changed += 1;
                // Changed: adapt slowly (an object that stays merges in).
                *bg += (now - *bg) / fade;
            } else {
                // Unchanged: follow the scene (and the exposure) quickly.
                *bg += (now - *bg) / 4;
            }
        }

        let permille = (u32::from(changed) * 1000 / CELLS as u32) as u16;
        let warming_up = self.frames <= u32::from(self.config.warm_up);
        if !warming_up && permille >= self.config.min_changed_permille {
            self.streak = self.streak.saturating_add(1);
        } else {
            self.streak = 0;
        }
        Motion {
            changed,
            permille,
            detected: self.streak >= self.config.min_frames.max(1),
        }
    }
}

/// Averages `map` down to the grid. `None` if the map is empty or `map` is
/// shorter than `size` says.
fn to_grid(map: &[u8], size: MapSize) -> Option<[i32; CELLS]> {
    if size.is_empty() || map.len() < size.len() {
        return None;
    }
    let mut sum = [0i32; CELLS];
    let mut count = [0i32; CELLS];
    for y in 0..size.height {
        let gy = y * GRID_H / size.height;
        for x in 0..size.width {
            let gx = x * GRID_W / size.width;
            let cell = gy * GRID_W + gx;
            sum[cell] += i32::from(map[y * size.width + x]);
            count[cell] += 1;
        }
    }
    // Maps smaller than the grid leave cells empty: copy a neighbour.
    let mut grid = [0i32; CELLS];
    for cell in 0..CELLS {
        grid[cell] = if count[cell] > 0 {
            sum[cell] / count[cell]
        } else if cell > 0 {
            grid[cell - 1]
        } else {
            0
        };
    }
    Some(grid)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// VGA map size: 80 x 60 blocks.
    const SIZE: MapSize = MapSize {
        width: 80,
        height: 60,
    };

    /// A scene: a gradient plus deterministic noise of +-`noise`.
    fn scene(frame: u32, noise: i32) -> std::vec::Vec<u8> {
        let mut map = std::vec::Vec::with_capacity(SIZE.len());
        let mut seed = frame.wrapping_mul(2_654_435_761).wrapping_add(1);
        for y in 0..SIZE.height {
            for x in 0..SIZE.width {
                seed ^= seed << 13;
                seed ^= seed >> 17;
                seed ^= seed << 5;
                let n = if noise > 0 {
                    (seed % (2 * noise as u32 + 1)) as i32 - noise
                } else {
                    0
                };
                map.push((60 + (x + y) as i32 + n).clamp(0, 255) as u8);
            }
        }
        map
    }

    /// Puts a bright 16 x 12 block object at (`x`, `y`).
    fn with_object(mut map: std::vec::Vec<u8>, x: usize, y: usize) -> std::vec::Vec<u8> {
        for row in y..y + 12 {
            for col in x..x + 16 {
                map[row * SIZE.width + col] = 240;
            }
        }
        map
    }

    fn warmed_up() -> MotionDetector {
        let mut d = MotionDetector::new(Config::default());
        for f in 0..160 {
            assert!(!d.update(&scene(f, 3), SIZE).detected, "frame {f}");
        }
        d
    }

    #[test]
    fn still_noisy_scene_is_not_motion() {
        let mut d = warmed_up();
        for f in 20..200 {
            let m = d.update(&scene(f, 4), SIZE);
            assert!(!m.detected, "frame {f}: {m:?}");
        }
    }

    #[test]
    fn appearing_object_is_motion() {
        let mut d = warmed_up();
        // Over the limit at once, reported from the third frame on.
        for f in 70..73 {
            let m = d.update(&with_object(scene(f, 3), 30, 20), SIZE);
            assert!(m.permille > 30, "frame {f}: {m:?}");
            assert_eq!(m.detected, f == 72, "frame {f}: {m:?}");
        }
    }

    #[test]
    fn moving_object_keeps_triggering_and_a_parked_one_fades() {
        let mut d = warmed_up();
        for (i, f) in (20..40).enumerate() {
            let m = d.update(&with_object(scene(f, 3), 2 + 3 * i, 20), SIZE);
            assert_eq!(m.detected, i >= 2, "frame {f}: {m:?}");
        }
        // The object stops; after a while it is part of the background.
        let mut last = Motion::default();
        for f in 40..400 {
            last = d.update(&with_object(scene(f, 3), 59, 20), SIZE);
        }
        assert!(!last.detected, "{last:?}");
    }

    #[test]
    fn lower_fade_absorbs_a_parked_object_sooner() {
        let frames_until_quiet = |fade| {
            let mut d = warmed_up();
            d.set_config(Config {
                fade,
                ..Config::default()
            });
            (0..1000)
                .skip(5)
                .find(|&f| !d.update(&with_object(scene(f, 3), 30, 20), SIZE).detected && f > 10)
                .unwrap()
        };
        assert!(frames_until_quiet(24) * 2 < frames_until_quiet(64));
    }

    #[test]
    fn single_garbled_frame_is_not_motion() {
        let mut d = warmed_up();
        for f in 70..100 {
            let map = if f % 10 == 0 {
                // Garbage, like a JPEG decoded after a damaged bit.
                scene(f, 0)
                    .iter()
                    .enumerate()
                    .map(|(i, _)| (i * 37 % 256) as u8)
                    .collect()
            } else {
                scene(f, 3)
            };
            let m = d.update(&map, SIZE);
            assert!(!m.detected, "frame {f}: {m:?}");
        }
    }

    #[test]
    fn brightness_change_is_not_motion() {
        let mut d = warmed_up();
        for f in 20..30 {
            let brighter: std::vec::Vec<u8> =
                scene(f, 3).iter().map(|&v| v.saturating_add(40)).collect();
            let m = d.update(&brighter, SIZE);
            assert!(!m.detected, "frame {f}: {m:?}");
        }
    }

    #[test]
    fn warm_up_and_size_change_never_trigger() {
        let mut d = MotionDetector::new(Config::default());
        assert!(!d.update(&scene(0, 3), SIZE).detected);
        // An object during the warm-up is learned, not reported.
        assert!(!d.update(&with_object(scene(1, 3), 30, 20), SIZE).detected);
        let mut d = warmed_up();
        let small = MapSize {
            width: 40,
            height: 30,
        };
        assert!(!d.update(&[0u8; 1200], small).detected);
        assert_eq!(d.update(&[], small), Motion::default());
    }
}
