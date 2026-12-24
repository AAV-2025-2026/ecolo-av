//! The steps in a signal: a jump of at least `least` from one sample to the next
//! (`tools/step_response.py` `steps`, ported).

/// One step: samples `first..last` hold the new value.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Step {
    /// The first sample at the new value.
    pub first: usize,
    /// One past the last sample before the next step (or the end).
    pub last: usize,
    /// The value before.
    pub from: f64,
    /// The value after.
    pub to: f64,
}

/// The steps in `asked`. Jumps on consecutive samples are one step (a value written in two
/// parts). A wobble smaller than `least` is not a step, and does not move the level the
/// next is judged from.
#[must_use]
pub fn steps(asked: &[f64], least: f64) -> Vec<Step> {
    let mut found: Vec<Step> = Vec::new();
    let Some(&first) = asked.first() else {
        return found;
    };
    let mut level = first;
    for (i, &v) in asked.iter().enumerate().skip(1) {
        if (v - level).abs() < least {
            continue;
        }
        match found.last_mut() {
            Some(last) if last.first == i - 1 => {
                last.last = asked.len();
                last.to = v;
            }
            last => {
                if let Some(last) = last {
                    last.last = i;
                }
                found.push(Step {
                    first: i,
                    last: asked.len(),
                    from: level,
                    to: v,
                });
            }
        }
        level = v;
    }
    found
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn steps_are_found_and_joined() {
        let s = steps(&[0.0, 0.0, 1.0, 2.0, 2.0, 2.1, 0.0, 0.0], 0.5);
        assert_eq!(s.len(), 2);
        assert_eq!(
            (s[0].first, s[0].last, s[0].from, s[0].to),
            (2, 6, 0.0, 2.0)
        );
        assert_eq!((s[1].first, s[1].last, s[1].to), (6, 8, 0.0));
        assert!(steps(&[], 0.5).is_empty());
    }
}
