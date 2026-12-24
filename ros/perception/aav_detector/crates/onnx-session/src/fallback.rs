//! Try the providers in turn until one opens; keep why each one before it didn't.
//!
//! On the Orin `auto` tries TensorRT, then CUDA, then the CPU ([`crate::Provider::ranked`]):
//! a JetPack without TensorRT's libraries, or an ONNX Runtime built without a provider, still
//! gets a detector, and the log says which one and why the faster ones were passed over.

use std::fmt;

use crate::Provider;

/// A provider that didn't open, and ONNX Runtime's reason.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Refusal {
    /// The provider tried.
    pub provider: Provider,
    /// Why it didn't open: the error's message.
    pub why: String,
}

impl fmt::Display for Refusal {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}: {}", self.provider, self.why)
    }
}

/// What [`first_that_opens`] found: the provider that opened, what it opened, and the
/// ones tried before it.
#[derive(Debug)]
pub struct Found<T> {
    /// The first provider that opened.
    pub provider: Provider,
    /// What `open` gave for it.
    pub opened: T,
    /// Those tried before it, in order, and why each didn't open.
    pub refused: Vec<Refusal>,
}

/// Call `open` for each candidate in order; return the first that opens, with the refusals
/// before it.
///
/// # Errors
///
/// Every refusal, in order, when none opens (or there were no candidates).
pub fn first_that_opens<T, E: fmt::Display>(
    candidates: &[Provider],
    mut open: impl FnMut(Provider) -> Result<T, E>,
) -> Result<Found<T>, Vec<Refusal>> {
    let mut refused = Vec::new();
    for &provider in candidates {
        match open(provider) {
            Ok(opened) => {
                return Ok(Found {
                    provider,
                    opened,
                    refused,
                })
            }
            Err(e) => refused.push(Refusal {
                provider,
                why: e.to_string(),
            }),
        }
    }
    Err(refused)
}

/// The refusals as one line for a log: `tensorrt: ...; cuda: ...`.
pub fn refusals_line(refused: &[Refusal]) -> String {
    refused
        .iter()
        .map(Refusal::to_string)
        .collect::<Vec<_>>()
        .join("; ")
}

#[cfg(test)]
mod tests {
    use super::*;
    use Provider::*;

    #[test]
    fn the_first_that_opens_wins_and_the_ones_before_say_why() {
        let mut tried = Vec::new();
        let found = first_that_opens(&[TensorRt, Cuda, Cpu], |p| {
            tried.push(p);
            match p {
                TensorRt => Err("libnvinfer.so.10: cannot open shared object file"),
                _ => Ok(p.name()),
            }
        })
        .unwrap();
        assert_eq!(found.provider, Cuda);
        assert_eq!(found.opened, "cuda");
        assert_eq!(
            found.refused,
            [Refusal {
                provider: TensorRt,
                why: "libnvinfer.so.10: cannot open shared object file".into()
            }]
        );
        // The CPU was never tried: CUDA opened first.
        assert_eq!(tried, [TensorRt, Cuda]);
    }

    #[test]
    fn the_cpu_catches_what_the_gpu_ones_drop() {
        let found = first_that_opens(&[TensorRt, Cuda, Cpu], |p| {
            if p == Cpu {
                Ok(())
            } else {
                Err("no GPU")
            }
        })
        .unwrap();
        assert_eq!(found.provider, Cpu);
        assert_eq!(
            refusals_line(&found.refused),
            "tensorrt: no GPU; cuda: no GPU"
        );
    }

    #[test]
    fn none_opening_is_every_reason_in_order() {
        let refused =
            first_that_opens(&[Cuda, Cpu], |p| Err::<(), _>(format!("{p} broke"))).unwrap_err();
        assert_eq!(refusals_line(&refused), "cuda: cuda broke; cpu: cpu broke");
        assert!(first_that_opens::<(), &str>(&[], |_| Ok(()))
            .unwrap_err()
            .is_empty());
    }

    #[test]
    fn a_first_success_has_no_refusals() {
        let found = first_that_opens(&[Cpu], |_| Ok::<_, &str>(1)).unwrap();
        assert!(found.refused.is_empty());
    }
}
