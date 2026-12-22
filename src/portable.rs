//! The functions of `f64` that each platform's C library rounds its own way —
//! sines and cosines, their inverses, exponentials, logarithms, powers, the
//! hypotenuse — as the `libm` crate computes them, the same on every
//! platform, a WebAssembly build's included (C-39).
//!
//! The rest of `f64`'s arithmetic is the same everywhere already: `+`, `−`,
//! `×`, `÷`, the square root and a fused multiply-add are rounded as IEEE 754
//! says, and a whole power (`powi`) is squarings and products. What the C
//! libraries make of a sine is not: Windows', glibc's and the one a
//! WebAssembly build carries differ in the last bit now and then, and a solve
//! that reads one of them through a Newton step and a tolerance can come out
//! a bit apart, or an iteration apart. With these, a sketch solved on one
//! platform is solved on any other to the last bit (`bindings/wasm/
//! agreement.json`, which a native build and the WebAssembly binding both
//! answer). glam is built with its `libm` feature, for its turns.
//!
//! The methods are named in words, so that one written the usual way is told
//! apart (`clippy.toml` refuses the usual ones in the crate).

/// [`f64`]'s transcendental functions, the same on every platform (see the
/// [module docs](self)).
pub(crate) trait Portable: Sized {
    /// `sin`.
    fn sine(self) -> f64;
    /// `cos`.
    fn cosine(self) -> f64;
    /// `(sin, cos)`.
    fn sine_cosine(self) -> (f64, f64);
    /// `tan`.
    fn tangent(self) -> f64;
    /// `asin`.
    fn arc_sine(self) -> f64;
    /// `acos`.
    fn arc_cosine(self) -> f64;
    /// `atan`.
    fn arc_tangent(self) -> f64;
    /// `atan2(self, x)`: the angle of `(x, self)`.
    fn arc_tangent2(self, x: f64) -> f64;
    /// `sinh`.
    fn hyperbolic_sine(self) -> f64;
    /// `cosh`.
    fn hyperbolic_cosine(self) -> f64;
    /// `exp`.
    fn exponential(self) -> f64;
    /// `ln`.
    fn logarithm(self) -> f64;
    /// `powf(self, e)`.
    fn power(self, e: f64) -> f64;
    /// `hypot(self, other)`: `√(self² + other²)` without overflow.
    fn hypotenuse(self, other: f64) -> f64;
}

impl Portable for f64 {
    fn sine(self) -> f64 {
        libm::sin(self)
    }
    fn cosine(self) -> f64 {
        libm::cos(self)
    }
    fn sine_cosine(self) -> (f64, f64) {
        libm::sincos(self)
    }
    fn tangent(self) -> f64 {
        libm::tan(self)
    }
    fn arc_sine(self) -> f64 {
        libm::asin(self)
    }
    fn arc_cosine(self) -> f64 {
        libm::acos(self)
    }
    fn arc_tangent(self) -> f64 {
        libm::atan(self)
    }
    fn arc_tangent2(self, x: f64) -> f64 {
        libm::atan2(self, x)
    }
    fn hyperbolic_sine(self) -> f64 {
        libm::sinh(self)
    }
    fn hyperbolic_cosine(self) -> f64 {
        libm::cosh(self)
    }
    fn exponential(self) -> f64 {
        libm::exp(self)
    }
    fn logarithm(self) -> f64 {
        libm::log(self)
    }
    fn power(self, e: f64) -> f64 {
        libm::pow(self, e)
    }
    fn hypotenuse(self, other: f64) -> f64 {
        libm::hypot(self, other)
    }
}

#[cfg(test)]
mod tests {
    use std::path::Path;

    /// The crate calls none of `f64`'s functions that a platform rounds its
    /// own way but through [`Portable`](super::Portable): one written the
    /// usual way, in code (not in a comment, where an example of the public
    /// interface may be), is found here. (An expression's own `sin` and the
    /// like, in the tests of `expression.rs`, are of `a()` and `b()`.)
    #[test]
    fn the_crate_calls_no_sine_of_the_platform() {
        const USUAL: [&str; 14] = [
            "sin", "cos", "sin_cos", "tan", "asin", "acos", "atan", "atan2", "sinh", "cosh", "exp",
            "ln", "powf", "hypot",
        ];
        fn files(dir: &Path, out: &mut Vec<std::path::PathBuf>) {
            for entry in std::fs::read_dir(dir).expect("a directory") {
                let path = entry.expect("an entry").path();
                if path.is_dir() {
                    files(&path, out);
                } else if path.extension().is_some_and(|e| e == "rs") {
                    out.push(path);
                }
            }
        }
        let mut all = Vec::new();
        files(&Path::new(env!("CARGO_MANIFEST_DIR")).join("src"), &mut all);
        let mut found = Vec::new();
        for path in all.iter().filter(|p| !p.ends_with("portable.rs")) {
            let text = std::fs::read_to_string(path).expect("a source");
            for (n, line) in text.lines().enumerate() {
                let code = line.split("//").next().unwrap_or("");
                for name in USUAL {
                    let call = format!(".{name}(");
                    for (at, _) in code.match_indices(&call) {
                        let receiver = &code[..at];
                        if !(receiver.ends_with("a()") || receiver.ends_with("b()")) {
                            found.push(format!("{}:{}: {}", path.display(), n + 1, line.trim()));
                        }
                    }
                }
            }
        }
        assert!(found.is_empty(), "{found:#?}");
    }
}
