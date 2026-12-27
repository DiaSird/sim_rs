//! Color scale for scalar fields.

/// Samples of the viridis color map, whose lightness increases steadily.
const VIRIDIS: [[f32; 3]; 9] = [
    [0.267, 0.005, 0.329],
    [0.279, 0.175, 0.483],
    [0.230, 0.322, 0.546],
    [0.173, 0.449, 0.558],
    [0.128, 0.567, 0.551],
    [0.158, 0.684, 0.502],
    [0.369, 0.789, 0.383],
    [0.678, 0.864, 0.190],
    [0.993, 0.906, 0.144],
];

/// Color for `t` in 0..=1. Values outside take the end colors and NaN is gray.
pub fn color(t: f32) -> [f32; 3] {
    if t.is_nan() {
        return [0.5; 3];
    }
    let x = t.clamp(0.0, 1.0) * (VIRIDIS.len() - 1) as f32;
    let i = (x as usize).min(VIRIDIS.len() - 2);
    let f = x - i as f32;
    std::array::from_fn(|c| f.mul_add(VIRIDIS[i + 1][c] - VIRIDIS[i][c], VIRIDIS[i][c]))
}

/// Color for a signed difference: blue at -1, light gray at 0 and red at 1.
pub fn signed(t: f32) -> [f32; 3] {
    const ENDS: [[f32; 3]; 2] = [[0.10, 0.38, 0.85], [0.86, 0.20, 0.15]];
    if t.is_nan() {
        return [0.5; 3];
    }
    let end = ENDS[usize::from(t > 0.0)];
    let f = t.abs().min(1.0);
    end.map(|c| f.mul_add(c - 0.88, 0.88))
}

/// Position of `value` in `range` as an opaque RGBA color.
pub fn rgba(value: f32, range: (f32, f32)) -> [u8; 4] {
    let [r, g, b] =
        color((value - range.0) / (range.1 - range.0)).map(|c| (c * 255.0).round() as u8);
    [r, g, b, 255]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn colormap_handles_out_of_range_and_nan() {
        assert_eq!(color(-3.0), VIRIDIS[0]);
        assert_eq!(color(f32::INFINITY), VIRIDIS[8]);
        assert_eq!(color(1.0), VIRIDIS[8]);
        assert_eq!(color(f32::NAN), [0.5; 3]);
        assert_eq!(rgba(5.0, (0.0, 1.0)), rgba(1.0, (0.0, 1.0)));
    }

    #[test]
    fn lightness_increases() {
        let light = |t: f32| {
            color(t)
                .iter()
                .zip([0.2126, 0.7152, 0.0722])
                .map(|(c, w)| c * w)
                .sum::<f32>()
        };
        assert!((1..=20).all(|i| light(i as f32 / 20.0) > light((i - 1) as f32 / 20.0)));
    }
}
