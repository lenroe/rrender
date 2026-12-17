pub(crate) const AVAILABLE: bool = cfg!(feature = "oidn");

#[cfg(not(feature = "oidn"))]
pub(crate) struct PreviewDenoiser;

#[cfg(not(feature = "oidn"))]
use {
    eframe::egui,
    rrender::{Frame, Renderer},
};

#[cfg(not(feature = "oidn"))]
impl PreviewDenoiser {
    pub(crate) fn new() -> Self {
        Self
    }

    pub(crate) fn update(&mut self, _: &egui::Context, _: &mut Renderer, _: f32) -> Option<egui::TextureId> {
        None
    }

    pub(crate) fn status(&self) -> Option<String> {
        None
    }

    pub(crate) fn frame(&self, _: u64) -> Option<&Frame> {
        None
    }
}

#[cfg(feature = "oidn")]
pub(crate) use worker::PreviewDenoiser;

#[cfg(feature = "oidn")]
mod worker {
    use std::sync::mpsc::{self, Receiver, Sender};
    use std::time::Instant;

    use eframe::egui;
    use rrender::{DenoiseInput, Denoiser, Frame, Renderer};

    use crate::viewer::SETTLE;

    struct Job {
        generation: u64,
        exposure: f32,
        input: DenoiseInput,
    }

    struct Done {
        generation: u64,
        exposure: f32,
        result: rrender::Result<(Frame, Vec<u8>)>,
    }

    struct Shown {
        generation: u64,
        samples: u32,
        exposure: f32,
        frame: Frame,
        texture: egui::TextureHandle,
    }

    pub(crate) struct PreviewDenoiser {
        jobs: Sender<Job>,
        done: Receiver<Done>,
        busy: bool,
        requested: (u64, u32),
        since: (u64, Instant),
        shown: Option<Shown>,
        error: Option<String>,
    }

    impl PreviewDenoiser {
        pub(crate) fn new() -> Self {
            let (jobs, job_rx) = mpsc::channel::<Job>();
            let (done_tx, done) = mpsc::channel();
            std::thread::spawn(move || {
                let mut denoiser: Option<Denoiser> = None;
                for job in job_rx {
                    let result = (|| {
                        let d = match &mut denoiser {
                            Some(d) => d,
                            None => denoiser.insert(Denoiser::new()?),
                        };
                        let frame = d.denoise(job.input)?;
                        let rgba = frame.color_rgba8(job.exposure);
                        Ok((frame, rgba))
                    })();
                    if done_tx.send(Done { generation: job.generation, exposure: job.exposure, result }).is_err() {
                        break;
                    }
                }
            });
            Self { jobs, done, busy: false, requested: (u64::MAX, 0), since: (u64::MAX, Instant::now()), shown: None, error: None }
        }

        pub(crate) fn update(&mut self, ctx: &egui::Context, renderer: &mut Renderer, exposure: f32) -> Option<egui::TextureId> {
            let generation = renderer.generation();
            if self.since.0 != generation {
                self.since = (generation, Instant::now());
                self.error = None;
            }
            self.shown = self.shown.take().filter(|s| s.generation == generation);

            while let Ok(done) = self.done.try_recv() {
                self.busy = false;
                match done.result {
                    Ok((frame, rgba)) if done.generation == generation => {
                        let image = color_image(&frame, &rgba);
                        let texture = match self.shown.take() {
                            Some(mut s) => {
                                s.texture.set(image, egui::TextureOptions::LINEAR);
                                s.texture
                            }
                            None => ctx.load_texture("denoised", image, egui::TextureOptions::LINEAR),
                        };
                        let samples = frame.samples;
                        self.shown = Some(Shown { generation, samples, exposure: done.exposure, frame, texture });
                        self.error = None;
                    }
                    Ok(_) => {}
                    Err(e) => self.error = Some(format!("denoiser: {e}")),
                }
            }

            let spp = renderer.samples();
            let (last_generation, last_spp) = self.requested;
            let due =
                if last_generation != generation { spp >= 4 } else { spp >= 4 * last_spp || (renderer.is_converged() && spp > last_spp) };
            if !self.busy && due && self.since.1.elapsed() >= SETTLE && self.error.is_none() {
                match renderer.read_for_denoising() {
                    Ok(input) => {
                        self.busy = self.jobs.send(Job { generation, exposure, input }).is_ok();
                        self.requested = (generation, spp);
                    }
                    Err(e) => self.error = Some(format!("denoiser: {e}")),
                }
            }
            if self.busy {
                ctx.request_repaint();
            } else if due {
                ctx.request_repaint_after(SETTLE);
            }

            let shown = self.shown.as_mut()?;
            if shown.exposure != exposure {
                let rgba = shown.frame.color_rgba8(exposure);
                shown.texture.set(color_image(&shown.frame, &rgba), egui::TextureOptions::LINEAR);
                shown.exposure = exposure;
            }
            Some(shown.texture.id())
        }

        pub(crate) fn status(&self) -> Option<String> {
            if let Some(e) = &self.error {
                return Some(e.clone());
            }
            self.shown.as_ref().map(|s| format!("denoised at {} spp", s.samples))
        }

        pub(crate) fn frame(&self, generation: u64) -> Option<&Frame> {
            self.shown.as_ref().filter(|s| s.generation == generation).map(|s| &s.frame)
        }
    }

    fn color_image(frame: &Frame, rgba: &[u8]) -> egui::ColorImage {
        egui::ColorImage::from_rgba_unmultiplied([frame.width as usize, frame.height as usize], rgba)
    }
}
