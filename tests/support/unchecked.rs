//! What a sketch read from a file can hold and its methods refuse: a
//! constraint, or an expression, put in without the check that
//! `add_constraint` and `set_constraint_expression` make (C-08). For the
//! tests of what `validate` and the rest make of such a sketch. (Through
//! JSON, as a file has it: so no value that is not finite.)

#![allow(dead_code)]

use gcs::{Constraint, Expr, Sketch};

/// `c` put into `sk` as one read from a file is, unchecked; its index.
pub fn unchecked(sk: &mut Sketch, c: Constraint) -> usize {
    let mut model = serde_json::to_value(&*sk).expect("a sketch is JSON");
    let list = model["constraints"]
        .as_array_mut()
        .expect("its constraints");
    list.push(serde_json::to_value(c).expect("a constraint is JSON"));
    *sk = serde_json::from_value(model).expect("read back");
    sk.constraints_len() - 1
}

/// `e` made the value of constraint `index` of `sk` as one read from a file
/// is, unchecked.
pub fn unchecked_expression(sk: &mut Sketch, index: usize, e: Expr) {
    let mut model = serde_json::to_value(&*sk).expect("a sketch is JSON");
    let list = model["expressions"]
        .as_array_mut()
        .expect("its expressions");
    if list.len() <= index {
        list.resize(index + 1, serde_json::Value::Null);
    }
    list[index] = serde_json::to_value(e).expect("an expression is JSON");
    *sk = serde_json::from_value(model).expect("read back");
}
