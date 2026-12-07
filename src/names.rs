//! Names a host gives entities and constraints, that stay theirs.
//!
//! An entity or constraint is addressed by its place in the list it was added
//! to, and that place holds until [`Sketch::compact`](crate::Sketch::compact)
//! takes out the slots of what was removed and numbers the rest anew. A name
//! does not move: it is the host's word for the thing, kept through every
//! edit and every compaction, and gone with the thing when that is removed
//! (and then free to name something else). A model saved with
//! [`interchange`](crate::interchange) keeps its names, so a host or an agent
//! that knows a model by its names reads it back the same way.
//!
//! Each container has its own names: a 2D sketch, a 3D sketch and the sketch
//! on each of its workplanes, an assembly (whose entities are its bodies). In
//! one container a name is the name of one entity and of nothing else, and of
//! one constraint and of nothing else; an entity and a constraint may share
//! one. A name is any text but the empty one.

use std::collections::BTreeMap;

use crate::edit::Renumbering;

/// The names of the entities and the constraints of a container (see the
/// [module docs](self)).
#[derive(Debug, Clone, Default, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct Names {
    /// The entities' (an assembly's: its bodies').
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Table::is_empty")
    )]
    #[cfg_attr(feature = "schema", schemars(with = "BTreeMap<String, usize>"))]
    entities: Table,
    /// The constraints'.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Table::is_empty")
    )]
    #[cfg_attr(feature = "schema", schemars(with = "BTreeMap<String, usize>"))]
    constraints: Table,
}

/// Why a name was not given.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NameError {
    /// The name is empty.
    Empty,
    /// There is no such entity or constraint: it never was, or it was removed.
    NoSuch,
    /// Another entity (or constraint) has the name: the id (or index) of it.
    Taken(usize),
}

impl std::fmt::Display for NameError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            NameError::Empty => write!(f, "a name cannot be empty"),
            NameError::NoSuch => write!(f, "there is no such entity or constraint"),
            NameError::Taken(by) => write!(f, "the name is taken, by number {by}"),
        }
    }
}

impl std::error::Error for NameError {}

impl Names {
    /// Whether nothing has a name.
    pub fn is_empty(&self) -> bool {
        self.entities.is_empty() && self.constraints.is_empty()
    }

    /// The name of entity `id`, if it has one.
    pub fn entity(&self, id: usize) -> Option<&str> {
        self.entities.name(id)
    }

    /// The entity named `name`, if there is one.
    pub fn entity_named(&self, name: &str) -> Option<usize> {
        self.entities.find(name)
    }

    /// The name of constraint `index`, if it has one.
    pub fn constraint(&self, index: usize) -> Option<&str> {
        self.constraints.name(index)
    }

    /// The constraint named `name`, if there is one.
    pub fn constraint_named(&self, name: &str) -> Option<usize> {
        self.constraints.find(name)
    }

    /// Every entity that has a name, with it, by id.
    pub fn entities(&self) -> impl Iterator<Item = (usize, &str)> {
        self.entities.iter()
    }

    /// Every constraint that has a name, with it, by index.
    pub fn constraints(&self) -> impl Iterator<Item = (usize, &str)> {
        self.constraints.iter()
    }

    /// Names entity `id` `name`, for one that is there (the container checks).
    pub(crate) fn set_entity(&mut self, id: usize, name: String) -> Result<(), NameError> {
        self.entities.set(id, name)
    }

    /// Names constraint `index` `name`, for one that is there.
    pub(crate) fn set_constraint(&mut self, index: usize, name: String) -> Result<(), NameError> {
        self.constraints.set(index, name)
    }

    /// Entity `id` is gone: so is its name.
    pub(crate) fn forget_entity(&mut self, id: usize) {
        self.entities.forget(id);
    }

    /// Constraint `index` is gone: so is its name.
    pub(crate) fn forget_constraint(&mut self, index: usize) {
        self.constraints.forget(index);
    }

    /// The names after a compaction, on the new ids and indices; those of
    /// what is gone go with it.
    pub(crate) fn renumber(&mut self, by: &Renumbering) {
        self.entities.renumber(|id| by.entity(id));
        self.constraints.renumber(|index| by.constraint(index));
    }

    /// What of the names does not fit the container, in words: a name on an
    /// entity or a constraint for which `entity` or `constraint` says there is
    /// none (past the end, or removed).
    #[cfg(feature = "serde")]
    pub(crate) fn misfits(
        &self,
        entity: impl Fn(usize) -> bool,
        constraint: impl Fn(usize) -> bool,
    ) -> Vec<String> {
        let entities = (self.entities.iter())
            .filter(|&(id, _)| !entity(id))
            .map(|(id, name)| format!("the name {name:?} is of entity {id}, which is not there"));
        let constraints = (self.constraints.iter())
            .filter(|&(index, _)| !constraint(index))
            .map(|(index, name)| {
                format!("the name {name:?} is of constraint {index}, which is not there")
            });
        entities.chain(constraints).collect()
    }
}

/// Names one to one with numbers. Written as an object from name to number.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(try_from = "BTreeMap<String, usize>", into = "BTreeMap<String, usize>")
)]
struct Table {
    number: BTreeMap<String, usize>,
    name: BTreeMap<usize, String>,
}

impl Table {
    fn is_empty(&self) -> bool {
        self.number.is_empty()
    }

    fn name(&self, number: usize) -> Option<&str> {
        self.name.get(&number).map(String::as_str)
    }

    fn find(&self, name: &str) -> Option<usize> {
        self.number.get(name).copied()
    }

    fn iter(&self) -> impl Iterator<Item = (usize, &str)> {
        self.name
            .iter()
            .map(|(&number, name)| (number, name.as_str()))
    }

    fn set(&mut self, number: usize, name: String) -> Result<(), NameError> {
        if name.is_empty() {
            return Err(NameError::Empty);
        }
        match self.find(&name) {
            Some(other) if other == number => return Ok(()),
            Some(other) => return Err(NameError::Taken(other)),
            None => {}
        }
        self.forget(number);
        self.number.insert(name.clone(), number);
        self.name.insert(number, name);
        Ok(())
    }

    fn forget(&mut self, number: usize) {
        if let Some(name) = self.name.remove(&number) {
            self.number.remove(&name);
        }
    }

    fn renumber(&mut self, new: impl Fn(usize) -> Option<usize>) {
        let kept = std::mem::take(&mut self.name).into_iter();
        let kept: Vec<(usize, String)> =
            kept.filter_map(|(n, name)| Some((new(n)?, name))).collect();
        self.number = kept.iter().map(|(n, name)| (name.clone(), *n)).collect();
        self.name = kept.into_iter().collect();
    }
}

impl TryFrom<BTreeMap<String, usize>> for Table {
    type Error = String;

    fn try_from(number: BTreeMap<String, usize>) -> Result<Self, String> {
        let mut name = BTreeMap::new();
        for (text, &n) in &number {
            if text.is_empty() {
                return Err("a name cannot be empty".into());
            }
            if let Some(other) = name.insert(n, text.clone()) {
                return Err(format!("number {n} has two names, {other:?} and {text:?}"));
            }
        }
        Ok(Self { number, name })
    }
}

impl From<Table> for BTreeMap<String, usize> {
    fn from(table: Table) -> Self {
        table.number
    }
}
