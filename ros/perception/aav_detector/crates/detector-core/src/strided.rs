//! A runtime's array, read out in plain row-major order: Core ML pads its outputs' rows (its
//! strides are not always the shape's), and may answer in half precision. No ROS, no Core ML:
//! tested on any computer.

/// The numbers of an array of `shape`, kept with `strides` (in elements), in row-major order.
/// `None` when an index would fall outside `data`, or the shape and strides differ in length.
pub fn gather<T: Copy>(data: &[T], shape: &[usize], strides: &[usize]) -> Option<Vec<T>> {
    if shape.len() != strides.len() {
        return None;
    }
    let count: usize = shape.iter().product();
    if count == 0 {
        return Some(Vec::new());
    }
    let last = shape
        .iter()
        .zip(strides)
        .map(|(&n, &s)| (n - 1) * s)
        .sum::<usize>();
    if last >= data.len() {
        return None;
    }
    let mut out = Vec::with_capacity(count);
    let mut index = vec![0usize; shape.len()];
    for _ in 0..count {
        let at: usize = index.iter().zip(strides).map(|(i, s)| i * s).sum();
        out.push(data[at]);
        // The next index, the last axis fastest.
        for (axis, n) in shape.iter().enumerate().rev() {
            index[axis] += 1;
            if index[axis] < *n {
                break;
            }
            index[axis] = 0;
        }
    }
    Some(out)
}

/// An IEEE 754 half-precision number's bits as an `f32`.
pub fn f16_to_f32(bits: u16) -> f32 {
    let sign = u32::from(bits >> 15) << 31;
    let exponent = u32::from((bits >> 10) & 0x1f);
    let fraction = u32::from(bits & 0x3ff);
    let value = match (exponent, fraction) {
        (0, 0) => sign,
        (0, _) => {
            // Subnormal: fraction x 2^-24.
            let magnitude = fraction as f32 * f32::from_bits(0x3380_0000);
            return if sign == 0 { magnitude } else { -magnitude };
        }
        (0x1f, 0) => sign | 0x7f80_0000,
        (0x1f, _) => sign | 0x7fc0_0000 | (fraction << 13),
        _ => sign | ((exponent + 112) << 23) | (fraction << 13),
    };
    f32::from_bits(value)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_packed_array_comes_out_as_it_went_in() {
        let data: Vec<u32> = (0..24).collect();
        assert_eq!(gather(&data, &[2, 3, 4], &[12, 4, 1]), Some(data));
    }

    #[test]
    fn padded_rows_are_skipped() {
        // 2 rows of 3, each padded to 4: the pad (99) never comes out.
        let data = [1, 2, 3, 99, 4, 5, 6, 99];
        assert_eq!(
            gather(&data, &[2, 3], &[4, 1]),
            Some(vec![1, 2, 3, 4, 5, 6])
        );
        // A leading axis of 1, as the model's (1, 300, 4).
        assert_eq!(
            gather(&data, &[1, 2, 3], &[8, 4, 1]),
            Some(vec![1, 2, 3, 4, 5, 6])
        );
    }

    #[test]
    fn strides_past_the_data_are_refused() {
        assert_eq!(gather(&[1, 2, 3], &[2, 2], &[2, 1]), None);
        assert_eq!(gather(&[1, 2, 3], &[3], &[1, 1]), None);
        assert_eq!(gather::<u8>(&[], &[0, 4], &[4, 1]), Some(vec![]));
    }

    #[test]
    fn half_precision_reads_as_its_value() {
        assert_eq!(f16_to_f32(0x0000), 0.0);
        assert_eq!(f16_to_f32(0x3c00), 1.0);
        assert_eq!(f16_to_f32(0xc000), -2.0);
        assert_eq!(f16_to_f32(0x3555), 0.333_251_95);
        assert_eq!(f16_to_f32(0x7bff), 65504.0);
        assert_eq!(f16_to_f32(0x0001), 5.960_464_5e-8);
        assert_eq!(f16_to_f32(0x7c00), f32::INFINITY);
        assert!(f16_to_f32(0x7e00).is_nan());
    }
}
