//! Self-contained H.264 / MP4 writer. Encodes `avc1` + `yuv420p` with even frame sizes.

use image::{imageops, Rgb, RgbImage};
use mp4::{
    AvcConfig, Bytes, MediaConfig, Mp4Config, Mp4Sample, Mp4Writer, TrackConfig, TrackType,
};
use openh264::encoder::{
    BitRate, Complexity, Encoder, EncoderConfig, FrameRate, FrameType, IntraFramePeriod, Profile,
    QpRange, RateControlMode, UsageType, VuiConfig,
};
use openh264::formats::{RgbSliceU8, YUVBuffer};
use openh264::nal_units;
use std::fs::{self, File};
use std::io::{self, Cursor, Seek, Write};
use std::path::Path;

/// Playback interval matching the previous GIF export (~28 FPS).
pub const FRAME_DURATION_MS: u32 = 36;
const TIMESCALE: u32 = 1000;
const MAX_WIDTH: u32 = 3840;
const MAX_HEIGHT: u32 = 2160;

/// Encode RGB frames to a broadly compatible H.264 MP4.
pub fn write_mp4(
    path: &Path,
    frames: &[RgbImage],
    mut progress: impl FnMut(usize, usize),
) -> io::Result<()> {
    write_mp4_timed(path, frames, FRAME_DURATION_MS, &mut progress)
}

/// Encode RGB frames with an explicit sample duration. Duration is clamped to ≥ 1 ms.
pub fn write_mp4_timed(
    path: &Path,
    frames: &[RgbImage],
    duration_ms: u32,
    progress: &mut impl FnMut(usize, usize),
) -> io::Result<()> {
    if frames.is_empty() {
        return Err(io::Error::new(io::ErrorKind::InvalidInput, "no frames"));
    }
    if let Some(dir) = path.parent() {
        if !dir.as_os_str().is_empty() {
            fs::create_dir_all(dir)?;
        }
    }
    let file = File::create(path)?;
    write_mp4_to_timed(file, frames, duration_ms, progress)
}

/// Encode frames into any seekable writer. Used by tests and `--self-test`.
pub fn write_mp4_to<W: Write + Seek>(
    writer: W,
    frames: &[RgbImage],
    progress: &mut impl FnMut(usize, usize),
) -> io::Result<()> {
    write_mp4_to_timed(writer, frames, FRAME_DURATION_MS, progress)
}

/// Encode frames with an explicit sample duration. Used by slow-motion export.
pub fn write_mp4_to_timed<W: Write + Seek>(
    writer: W,
    frames: &[RgbImage],
    duration_ms: u32,
    progress: &mut impl FnMut(usize, usize),
) -> io::Result<()> {
    if frames.is_empty() {
        return Err(io::Error::new(io::ErrorKind::InvalidInput, "no frames"));
    }
    let duration_ms = duration_ms.max(1);

    let prepared: Vec<RgbImage> = frames.iter().map(prepare_frame).collect();
    let width = prepared[0].width();
    let height = prepared[0].height();
    if width > u16::MAX as u32 || height > u16::MAX as u32 {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "frame is too large for MP4",
        ));
    }

    let config = EncoderConfig::new()
        .debug(false)
        .usage_type(UsageType::ScreenContentRealTime)
        .rate_control_mode(RateControlMode::Off)
        .qp(QpRange::new(10, 28))
        .bitrate(BitRate::from_bps(8_000_000))
        .max_frame_rate(FrameRate::from_hz(1000.0 / duration_ms as f32))
        .skip_frames(false)
        .profile(Profile::Baseline)
        .complexity(Complexity::Medium)
        .intra_frame_period(IntraFramePeriod::from_num_frames(28))
        .scene_change_detect(true)
        .adaptive_quantization(false)
        .background_detection(false)
        .vui(VuiConfig::bt601())
        .num_threads(1);
    let mut encoder = Encoder::with_api_config(openh264::OpenH264API::from_source(), config)
        .map_err(encode_err)?;

    let total = prepared.len();
    let mut pending: Vec<(Vec<u8>, bool)> = Vec::with_capacity(total);
    let mut sps: Option<Vec<u8>> = None;
    let mut pps: Option<Vec<u8>> = None;

    for (i, frame) in prepared.iter().enumerate() {
        let sized = if frame.width() != width || frame.height() != height {
            imageops::resize(frame, width, height, imageops::FilterType::Triangle)
        } else {
            frame.clone()
        };
        let rgb = RgbSliceU8::new(sized.as_raw(), (width as usize, height as usize));
        let yuv = YUVBuffer::from_rgb8_source(rgb);
        let bitstream = encoder.encode(&yuv).map_err(encode_err)?;
        let annex_b = bitstream.to_vec();
        let (frame_sps, frame_pps, sample, is_sync) = split_access_unit(&annex_b, bitstream.frame_type());
        if sps.is_none() {
            sps = frame_sps;
        }
        if pps.is_none() {
            pps = frame_pps;
        }
        if sample.is_empty() {
            return Err(io::Error::new(
                io::ErrorKind::Other,
                "H.264 encoder produced an empty frame",
            ));
        }
        pending.push((sample, is_sync));
        progress(i + 1, total);
    }

    let sps = sps.ok_or_else(|| io::Error::new(io::ErrorKind::Other, "missing H.264 SPS"))?;
    let pps = pps.ok_or_else(|| io::Error::new(io::ErrorKind::Other, "missing H.264 PPS"))?;

    let mp4_cfg = Mp4Config {
        major_brand: str::parse("isom").unwrap(),
        minor_version: 512,
        compatible_brands: vec![
            str::parse("isom").unwrap(),
            str::parse("iso2").unwrap(),
            str::parse("avc1").unwrap(),
            str::parse("mp41").unwrap(),
        ],
        timescale: TIMESCALE,
    };
    let mut mp4 = Mp4Writer::write_start(writer, &mp4_cfg).map_err(mp4_err)?;
    mp4.add_track(&TrackConfig {
        track_type: TrackType::Video,
        timescale: TIMESCALE,
        language: "und".into(),
        media_conf: MediaConfig::AvcConfig(AvcConfig {
            width: width as u16,
            height: height as u16,
            seq_param_set: sps,
            pic_param_set: pps,
        }),
    })
    .map_err(mp4_err)?;

    for (i, (bytes, is_sync)) in pending.into_iter().enumerate() {
        mp4.write_sample(
            1,
            &Mp4Sample {
                start_time: i as u64 * duration_ms as u64,
                duration: duration_ms,
                rendering_offset: 0,
                is_sync,
                bytes: Bytes::from(bytes),
            },
        )
        .map_err(mp4_err)?;
    }
    mp4.write_end().map_err(mp4_err)?;
    Ok(())
}

/// Write a tiny synthetic MP4 and confirm `ftyp` / `moov` / `avc1` plus non-zero size.
pub fn self_test_mp4() -> Result<(), String> {
    let frames = synthetic_frames();
    let mut cursor = Cursor::new(Vec::new());
    write_mp4_to(&mut cursor, &frames, &mut |_, _| {}).map_err(|e| e.to_string())?;
    let data = cursor.into_inner();
    validate_mp4_bytes(&data)
}

pub fn validate_mp4_bytes(data: &[u8]) -> Result<(), String> {
    if data.len() < 32 {
        return Err(format!("MP4 too small: {} bytes", data.len()));
    }
    if data.get(4..8) != Some(b"ftyp") {
        return Err("MP4 missing ftyp header".into());
    }
    if !contains_box(data, b"moov") {
        return Err("MP4 missing moov box".into());
    }
    if !contains_box(data, b"avc1") {
        return Err("MP4 missing avc1 sample entry".into());
    }
    if !contains_box(data, b"mdat") {
        return Err("MP4 missing mdat box".into());
    }
    Ok(())
}

fn synthetic_frames() -> Vec<RgbImage> {
    (0..6)
        .map(|i| {
            let mut img = RgbImage::from_pixel(64, 48, Rgb([0x14, 0x18, 0x20]));
            let x0 = 4 + i * 6;
            for y in 8..40 {
                for x in x0..(x0 + 10).min(60) {
                    img.put_pixel(x, y, Rgb([0xE0, 0x70 + i as u8 * 8, 0x30]));
                }
            }
            img
        })
        .collect()
}

fn prepare_frame(src: &RgbImage) -> RgbImage {
    let mut img = src.clone();
    if img.width() > MAX_WIDTH || img.height() > MAX_HEIGHT {
        let scale = (MAX_WIDTH as f32 / img.width() as f32)
            .min(MAX_HEIGHT as f32 / img.height() as f32)
            .min(1.0);
        let w = ((img.width() as f32 * scale).round() as u32).max(2);
        let h = ((img.height() as f32 * scale).round() as u32).max(2);
        img = imageops::resize(&img, w, h, imageops::FilterType::Triangle);
    }
    even_pad(&img)
}

fn even_pad(src: &RgbImage) -> RgbImage {
    let w = src.width() + (src.width() % 2);
    let h = src.height() + (src.height() % 2);
    if w == src.width() && h == src.height() {
        return src.clone();
    }
    let mut out = RgbImage::from_pixel(w, h, Rgb([0x14, 0x14, 0x14]));
    for y in 0..src.height() {
        for x in 0..src.width() {
            out.put_pixel(x, y, *src.get_pixel(x, y));
        }
    }
    if w > src.width() {
        let x = src.width() - 1;
        for y in 0..src.height() {
            out.put_pixel(src.width(), y, *src.get_pixel(x, y));
        }
    }
    if h > src.height() {
        let y = src.height() - 1;
        for x in 0..w {
            let px = *out.get_pixel(x.min(src.width() - 1), y);
            out.put_pixel(x, src.height(), px);
        }
    }
    out
}

fn split_access_unit(
    annex_b: &[u8],
    frame_type: FrameType,
) -> (Option<Vec<u8>>, Option<Vec<u8>>, Vec<u8>, bool) {
    let mut sps = None;
    let mut pps = None;
    let mut sample = Vec::new();
    let mut saw_idr = false;
    for nal in nal_units(annex_b) {
        let payload = strip_start_code(nal);
        if payload.is_empty() {
            continue;
        }
        match payload[0] & 0x1F {
            7 => sps = Some(payload.to_vec()),
            8 => pps = Some(payload.to_vec()),
            9 => {}
            5 => {
                saw_idr = true;
                push_avcc(&mut sample, payload);
            }
            _ => push_avcc(&mut sample, payload),
        }
    }
    let is_sync = saw_idr || matches!(frame_type, FrameType::IDR | FrameType::I);
    (sps, pps, sample, is_sync)
}

fn strip_start_code(nal: &[u8]) -> &[u8] {
    if nal.starts_with(&[0, 0, 0, 1]) {
        &nal[4..]
    } else if nal.starts_with(&[0, 0, 1]) {
        &nal[3..]
    } else {
        nal
    }
}

fn push_avcc(dst: &mut Vec<u8>, nal: &[u8]) {
    dst.extend_from_slice(&(nal.len() as u32).to_be_bytes());
    dst.extend_from_slice(nal);
}

fn contains_box(data: &[u8], name: &[u8; 4]) -> bool {
    data.windows(4).any(|w| w == name)
}

fn encode_err(e: openh264::Error) -> io::Error {
    io::Error::new(io::ErrorKind::Other, e.to_string())
}

fn mp4_err(e: mp4::Error) -> io::Error {
    io::Error::new(io::ErrorKind::Other, e.to_string())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tiny_mp4_has_ftyp_moov_and_nonzero_size() {
        self_test_mp4().expect("synthetic MP4");
    }

    #[test]
    fn odd_frames_are_padded_to_even_yuv420() {
        let odd = RgbImage::from_pixel(63, 47, Rgb([20, 40, 80]));
        let even = prepare_frame(&odd);
        assert_eq!(even.width() % 2, 0);
        assert_eq!(even.height() % 2, 0);
        assert_eq!(even.dimensions(), (64, 48));
    }
}
