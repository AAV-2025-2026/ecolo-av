//! The screenshot's panels: egui's picture laid over the scene's (`--screenshot`).
//!
//! The scene draws into one off-screen picture and egui into another, transparent one
//! (egui on the scene's own picture made Bevy 0.20 pair the window's colour with the
//! picture's depth, a validation error). The two are joined here, on the CPU, once.
//!
//! Both are RGBA, 8 bits, sRGB, the same size. egui's picture is premultiplied (its pass
//! blends onto a clear, transparent picture), so "over" is `glass + scene x (1 - alpha)`.

/// Lay `glass` (premultiplied RGBA) over `scene` (RGBA), in place. Pictures of different
/// sizes are left as they are: returns false.
#[must_use]
pub fn lay_over(scene: &mut [u8], glass: &[u8]) -> bool {
    if scene.len() != glass.len() || !scene.len().is_multiple_of(4) {
        return false;
    }
    for (s, g) in scene
        .as_chunks_mut::<4>()
        .0
        .iter_mut()
        .zip(glass.as_chunks::<4>().0)
    {
        let keep = 255 - u16::from(g[3]);
        for (sc, gc) in s[..3].iter_mut().zip(&g[..3]) {
            let mixed = u16::from(*gc) + (u16::from(*sc) * keep + 127) / 255;
            *sc = mixed.min(255) as u8;
        }
        s[3] = 255;
    }
    true
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn clear_glass_keeps_the_scene_and_solid_glass_covers_it() {
        let mut scene = vec![10, 20, 30, 255, 10, 20, 30, 255];
        let glass = vec![0, 0, 0, 0, 200, 100, 50, 255];
        assert!(lay_over(&mut scene, &glass));
        assert_eq!(scene, vec![10, 20, 30, 255, 200, 100, 50, 255]);
    }

    #[test]
    fn half_glass_mixes_and_sizes_must_match() {
        // Premultiplied: half-white is (128, 128, 128, 128).
        let mut scene = vec![0, 0, 200, 255];
        assert!(lay_over(&mut scene, &[128, 128, 128, 128]));
        assert_eq!(scene, vec![128, 128, 228, 255]);
        assert!(!lay_over(&mut scene, &[0, 0, 0]));
    }
}
