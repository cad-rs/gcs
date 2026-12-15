//! Other solutions of a sketch its dimensions define, the nearest first
//! ([`crate::Sketch::alternatives`]): the other ways a mechanism goes
//! together, a figure turned over, an arc on the other side of its line.
//!
//! A sketch with no freedom left has its solutions apart from each other, but
//! so many of them that listing them all says nothing: every line of a
//! rectangle can point the other way, every tangency touch from either side,
//! and they combine (in the 2D corpus, sixty-four tries found up to 43 for one
//! case, and more tries more). What is worth having is the few nearest what the
//! sketch is. They are looked for from two kinds of start: each constraint with
//! a side put on its other one ([`crate::Sketch::flip`]), and the sketch moved
//! off where it stands by a tenth of its size, three tenths, its whole size,
//! three times it, again and again, the same way each time. Every start is
//! solved (without restarts); what converges and is not one found already is
//! an alternative; the nearest come first. A sketch that can still move has its
//! solutions in a continuum, and none is offered.

use crate::{Sketch, SolveOptions};

/// A solution of a sketch other than the one it stands at
/// ([`Sketch::alternatives`]).
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct Alternative {
    /// Every parameter of the sketch, as [`Sketch::params_snapshot`] has them.
    pub params: Vec<f64>,
    /// How far it is from where the sketch stands: the length of the change of
    /// its parameters.
    pub distance: f64,
}

/// The shares of its size a sketch is moved off by, in turn.
const SCALES: [f64; 4] = [0.1, 0.3, 1.0, 3.0];

impl Sketch {
    /// Up to `count` solutions of the sketch other than the one it stands at,
    /// the nearest first, from its flips and `tries` starts around it (see
    /// [`crate::alternatives`]); the same every time. Empty for a sketch that
    /// does not solve where it stands, or can still move. The sketch is not
    /// touched.
    pub fn alternatives(&self, count: usize, tries: usize) -> Vec<Alternative> {
        let options = crate::sketch::once(&SolveOptions::default());
        let mut here = self.clone();
        if !here.solve_with(&options).converged || here.dof() != 0 {
            return Vec::new();
        }
        let base = here.params.clone();
        let size = crate::numerics::extent(&base).max(f64::MIN_POSITIVE);
        let apart = |a: &[f64], b: &[f64]| {
            let most = a.iter().zip(b).map(|(x, y)| (x - y).abs());
            most.fold(0.0_f64, f64::max) > 1e-6 * size
        };
        let mut found: Vec<Vec<f64>> = Vec::new();
        let mut keep = |params: Vec<f64>| {
            if apart(&params, &base) && found.iter().all(|f| apart(f, &params)) {
                found.push(params);
            }
        };
        for c in 0..here.constraints.len() {
            let mut flipped = here.clone();
            if flipped.flip_with(c, &options).is_some_and(|r| r.converged) {
                keep(flipped.params);
            }
        }
        let mut next = crate::numerics::uniform(0x616c_7465_726e);
        for k in 0..tries {
            let scale = SCALES[k % SCALES.len()] * size;
            let mut start = base.clone();
            for (p, value) in start.iter_mut().enumerate() {
                if !here.fixed[p] {
                    *value += scale * (2.0 * next() - 1.0);
                }
            }
            let mut moved = here.clone();
            moved.params = start;
            if moved.solve_with(&options).converged {
                keep(moved.params);
            }
        }
        let distance = |p: &[f64]| {
            let squares = p.iter().zip(&base).map(|(x, y)| (x - y) * (x - y));
            squares.sum::<f64>().sqrt()
        };
        let mut out: Vec<Alternative> = (found.into_iter())
            .map(|params| Alternative {
                distance: distance(&params),
                params,
            })
            .collect();
        out.sort_by(|a, b| a.distance.total_cmp(&b.distance));
        out.truncate(count);
        out
    }
}
