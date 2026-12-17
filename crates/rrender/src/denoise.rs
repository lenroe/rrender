use std::ptr::NonNull;

use crate::{Error, Frame, Result};

fn oidn_err(e: impl std::fmt::Debug) -> Error {
    Error::Denoise(format!("{e:?}"))
}

pub struct DenoiseInput {
    pub(crate) frame: Frame,
    pub(crate) albedo: Vec<f32>,
    pub(crate) normal: Vec<f32>,
}

impl DenoiseInput {
    pub fn frame(&self) -> &Frame {
        &self.frame
    }
}

pub struct Denoiser {
    filter: Option<(oidn::RayTracing<'static>, usize, usize)>,
    device: NonNull<oidn::Device>,
    color: Vec<f32>,
    output: Vec<f32>,
}

// SAFETY: `oidn::Device` is Send, and the filter that borrows it moves and drops together with it.
unsafe impl Send for Denoiser {}

impl Denoiser {
    pub fn new() -> Result<Self> {
        let device = NonNull::from(Box::leak(Box::new(oidn::Device::new().map_err(oidn_err)?)));
        Ok(Self { filter: None, device, color: Vec::new(), output: Vec::new() })
    }

    fn device(&self) -> &'static oidn::Device {
        // SAFETY: the device is freed only in `drop`, after the filter that holds this reference.
        unsafe { self.device.as_ref() }
    }

    pub fn denoise(&mut self, input: DenoiseInput) -> Result<Frame> {
        let DenoiseInput { mut frame, albedo, normal } = input;
        self.denoise_in_place(&mut frame, &albedo, &normal)?;
        Ok(frame)
    }

    pub(crate) fn denoise_in_place(&mut self, frame: &mut Frame, albedo: &[f32], normal: &[f32]) -> Result<()> {
        let (w, h) = (frame.width as usize, frame.height as usize);
        self.color.clear();
        self.color.extend(frame.color.iter().flat_map(|c| [c[0], c[1], c[2]]));
        self.output.resize(self.color.len(), 0.0);

        if self.filter.as_ref().is_none_or(|(_, fw, fh)| (*fw, *fh) != (w, h)) {
            self.filter = None;
            let mut filter = oidn::RayTracing::try_new(self.device()).map_err(oidn_err)?;
            filter.image_dimensions(w, h).hdr(true).srgb(false);
            self.filter = Some((filter, w, h));
        }
        let (filter, _, _) = self.filter.as_mut().expect("created above");
        filter.albedo_normal(albedo, normal).filter(&self.color, &mut self.output).map_err(oidn_err)?;
        self.device().get_error().map_err(oidn_err)?;

        for (c, rgb) in frame.color.iter_mut().zip(self.output.as_chunks::<3>().0) {
            c[..3].copy_from_slice(rgb);
        }
        Ok(())
    }
}

impl Drop for Denoiser {
    fn drop(&mut self) {
        self.filter = None;
        // SAFETY: `device` came from `Box::leak` in `new`, and its only borrower, the filter,
        // was dropped just above.
        unsafe { drop(Box::from_raw(self.device.as_ptr())) };
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn renderer_and_denoiser_can_move_to_another_thread() {
        fn assert_send<T: Send>() {}
        assert_send::<super::Denoiser>();
        assert_send::<crate::Renderer>();
    }
}
