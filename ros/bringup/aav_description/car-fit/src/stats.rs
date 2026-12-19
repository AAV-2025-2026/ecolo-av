//! NumPy's few helpers the ports need, written to give NumPy's answers: `linspace`,
//! `logspace`, `gradient` (uneven steps), `interp`, `median`, the first `argmin` and
//! `argmax`.

/// `np.linspace(start, stop, num)`: `arange(num) * step + start`, the last set to `stop`.
pub fn linspace(start: f64, stop: f64, num: usize) -> Vec<f64> {
    if num == 0 {
        return Vec::new();
    }
    if num == 1 {
        return vec![start];
    }
    let step = (stop - start) / (num - 1) as f64;
    let mut y: Vec<f64> = (0..num).map(|i| i as f64 * step + start).collect();
    y[num - 1] = stop;
    y
}

/// `np.logspace(start, stop, num)`: 10 to each of `linspace`'s.
pub fn logspace(start: f64, stop: f64, num: usize) -> Vec<f64> {
    linspace(start, stop, num)
        .into_iter()
        .map(|y| 10f64.powf(y))
        .collect()
}

/// `np.gradient(f, x)`: second-order central differences inside (uneven steps), one-sided
/// at the ends. Needs at least 2 points (else zeros).
pub fn gradient(f: &[f64], x: &[f64]) -> Vec<f64> {
    let n = f.len();
    if n < 2 || x.len() != n {
        return vec![0.0; n];
    }
    let mut out = vec![0.0; n];
    for i in 1..n - 1 {
        let hd = x[i] - x[i - 1];
        let hs = x[i + 1] - x[i];
        let a = -hs / (hd * (hd + hs));
        let b = (hs - hd) / (hd * hs);
        let c = hd / (hs * (hd + hs));
        out[i] = a * f[i - 1] + b * f[i] + c * f[i + 1];
    }
    out[0] = (f[1] - f[0]) / (x[1] - x[0]);
    out[n - 1] = (f[n - 1] - f[n - 2]) / (x[n - 1] - x[n - 2]);
    out
}

/// `np.interp(at, xs, ys)`: straight lines between the points, held flat past the ends.
pub fn interp(at: f64, xs: &[f64], ys: &[f64]) -> f64 {
    let n = xs.len();
    if n == 0 {
        return f64::NAN;
    }
    if at <= xs[0] {
        return ys[0];
    }
    if at >= xs[n - 1] {
        return ys[n - 1];
    }
    let j = xs.partition_point(|&x| x <= at);
    let (x0, x1, y0, y1) = (xs[j - 1], xs[j], ys[j - 1], ys[j]);
    let slope = (y1 - y0) / (x1 - x0);
    slope * (at - x0) + y0
}

/// `np.median`: the middle value, or the mean of the middle two. NaN for none.
pub fn median(values: &[f64]) -> f64 {
    let mut v = values.to_vec();
    v.sort_by(f64::total_cmp);
    let n = v.len();
    match n {
        0 => f64::NAN,
        _ if n % 2 == 1 => v[n / 2],
        _ => (v[n / 2 - 1] + v[n / 2]) / 2.0,
    }
}

/// The mean (NaN for none).
pub fn mean(values: &[f64]) -> f64 {
    values.iter().sum::<f64>() / values.len() as f64
}

/// The population variance (`np.var`, ddof 0).
pub fn var(values: &[f64]) -> f64 {
    let m = mean(values);
    values.iter().map(|v| (v - m) * (v - m)).sum::<f64>() / values.len() as f64
}

/// The first index of the least value (`np.argmin`); 0 for none.
pub fn argmin(values: &[f64]) -> usize {
    values
        .iter()
        .enumerate()
        .fold(
            (0, f64::INFINITY),
            |(bi, bv), (i, &v)| {
                if v < bv {
                    (i, v)
                } else {
                    (bi, bv)
                }
            },
        )
        .0
}

/// The first index of the greatest value (`np.argmax`); 0 for none.
pub fn argmax(values: &[f64]) -> usize {
    values
        .iter()
        .enumerate()
        .fold((0, f64::NEG_INFINITY), |(bi, bv), (i, &v)| {
            if v > bv {
                (i, v)
            } else {
                (bi, bv)
            }
        })
        .0
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn numpy_answers() {
        assert_eq!(linspace(0.0, 1.0, 5), vec![0.0, 0.25, 0.5, 0.75, 1.0]);
        assert_eq!(logspace(0.0, 2.0, 3), vec![1.0, 10.0, 100.0]);
        // x² on uneven steps: exact inside for a parabola.
        let x = [0.0, 1.0, 3.0, 4.0];
        let f: Vec<f64> = x.iter().map(|v| v * v).collect();
        let g = gradient(&f, &x);
        assert!((g[1] - 2.0).abs() < 1e-12 && (g[2] - 6.0).abs() < 1e-12);
        assert_eq!(interp(2.0, &[1.0, 3.0], &[10.0, 30.0]), 20.0);
        assert_eq!(interp(-1.0, &[1.0, 3.0], &[10.0, 30.0]), 10.0);
        assert_eq!(median(&[3.0, 1.0, 2.0, 10.0]), 2.5);
        assert_eq!(argmin(&[2.0, 1.0, 1.0]), 1);
        assert_eq!(argmax(&[2.0, 5.0, 5.0]), 1);
    }
}
