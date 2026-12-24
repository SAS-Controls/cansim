//! Playback speed clamp and frame-timing math for the viewer and MP4 export.

/// Slowest Speed slider value. Slow motion below the old 0.25 floor.
pub const PLAY_SPEED_MIN: f32 = 0.02;
/// Fastest Speed slider value.
pub const PLAY_SPEED_MAX: f32 = 4.0;
/// Nominal frame interval at 1.00×, matching the MP4 export cadence.
pub const PLAY_FRAME_MS: f32 = 36.0;
/// Keep exported clips near this hold so a very slow speed repeats frames
/// instead of writing a near-zero frame rate.
const MP4_MAX_HOLD_MS: f32 = 100.0;

/// Keep a typed or dragged Speed inside 0.02×–4.00×.
pub fn clamp_play_speed(speed: f32) -> f32 {
    if !speed.is_finite() {
        return 1.0;
    }
    speed.clamp(PLAY_SPEED_MIN, PLAY_SPEED_MAX)
}

/// Seconds between live frame advances at this Speed.
pub fn live_frame_interval_s(speed: f32) -> f32 {
    (PLAY_FRAME_MS / 1000.0) / clamp_play_speed(speed)
}

/// MP4 hold plan: `(repeat each source frame, sample duration ms)`.
///
/// Duration is always at least 1 ms, so the file never lands on 0 fps.
pub fn mp4_timing(speed: f32) -> (u32, u32) {
    let speed = clamp_play_speed(speed);
    let display_ms = (PLAY_FRAME_MS / speed).max(1.0);
    if display_ms <= MP4_MAX_HOLD_MS {
        (1, display_ms.round().max(1.0) as u32)
    } else {
        let hold = (display_ms / PLAY_FRAME_MS).round().max(1.0) as u32;
        (hold, PLAY_FRAME_MS as u32)
    }
}

/// Output frame rate implied by [`mp4_timing`]. Always positive.
pub fn mp4_fps(speed: f32) -> f32 {
    let (_hold, duration_ms) = mp4_timing(speed);
    1000.0 / duration_ms.max(1) as f32
}

/// Repeat each source frame so a slow export still plays near 28 fps.
pub fn expand_mp4_holds<T: Clone>(frames: &[T], speed: f32) -> Vec<T> {
    let (hold, _) = mp4_timing(speed);
    if hold <= 1 {
        return frames.to_vec();
    }
    let mut out = Vec::with_capacity(frames.len().saturating_mul(hold as usize));
    for frame in frames {
        for _ in 0..hold {
            out.push(frame.clone());
        }
    }
    out
}

/// Fast check used by `--self-test`.
pub fn self_test_playback() -> Result<(), String> {
    if (clamp_play_speed(0.02) - 0.02).abs() > 1.0e-6 {
        return Err("0.02 playback speed was rejected".into());
    }
    if (clamp_play_speed(0.019) - PLAY_SPEED_MIN).abs() > 1.0e-6 {
        return Err("playback speed below 0.02 was not clamped".into());
    }
    if (clamp_play_speed(0.0) - PLAY_SPEED_MIN).abs() > 1.0e-6 {
        return Err("zero playback speed was not clamped to 0.02".into());
    }
    let dt_002 = live_frame_interval_s(0.02);
    let dt_005 = live_frame_interval_s(0.05);
    if (dt_002 - 1.8).abs() > 1.0e-4 {
        return Err(format!("0.02× live interval {dt_002} s, expected 1.8 s"));
    }
    if (dt_005 - 0.72).abs() > 1.0e-4 {
        return Err(format!("0.05× live interval {dt_005} s, expected 0.72 s"));
    }
    for speed in [0.02f32, 0.05] {
        let (hold, duration_ms) = mp4_timing(speed);
        if duration_ms == 0 {
            return Err(format!("{speed}× MP4 duration collapsed to 0 ms"));
        }
        if mp4_fps(speed) <= 0.0 {
            return Err(format!("{speed}× MP4 frame rate collapsed to 0"));
        }
        let shown_s = hold as f32 * duration_ms as f32 / 1000.0;
        let expect_s = live_frame_interval_s(speed);
        if (shown_s - expect_s).abs() > 0.02 {
            return Err(format!(
                "{speed}× MP4 hold {shown_s} s does not match live interval {expect_s} s"
            ));
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn play_speed_clamps_to_two_hundredths() {
        assert!((clamp_play_speed(0.02) - 0.02).abs() < 1.0e-6);
        assert!((clamp_play_speed(0.05) - 0.05).abs() < 1.0e-6);
        assert!((clamp_play_speed(0.019) - 0.02).abs() < 1.0e-6);
        assert!((clamp_play_speed(-3.0) - 0.02).abs() < 1.0e-6);
        assert!((clamp_play_speed(9.0) - 4.0).abs() < 1.0e-6);
        assert!((clamp_play_speed(f32::NAN) - 1.0).abs() < 1.0e-6);
    }

    #[test]
    fn live_and_mp4_timing_stay_smooth_at_slow_speeds() {
        self_test_playback().expect("playback timing");
        assert!((live_frame_interval_s(1.0) - 0.036).abs() < 1.0e-6);
        assert!((live_frame_interval_s(0.25) - 0.144).abs() < 1.0e-5);
        let (hold_002, dur_002) = mp4_timing(0.02);
        let (hold_005, dur_005) = mp4_timing(0.05);
        assert!(hold_002 >= 1 && dur_002 >= 1);
        assert!(hold_005 >= 1 && dur_005 >= 1);
        assert!(mp4_fps(0.02) > 1.0);
        assert!(mp4_fps(0.05) > 1.0);
        let held = expand_mp4_holds(&[1, 2, 3], 0.05);
        assert_eq!(held.len(), 3 * hold_005 as usize);
        assert_eq!(held[0], 1);
        assert_eq!(*held.last().unwrap(), 3);
    }
}
