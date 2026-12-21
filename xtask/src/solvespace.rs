//! SolveSpace models (`.slvs`): text, a record a few lines each (`key=value`
//! lines, then `AddGroup`, `AddParam`, `AddRequest`, `AddEntity` or
//! `AddConstraint`). SolveSpace solves a model a group at a time, each with
//! what earlier groups made held; so a case is a group that has constraints
//! (`<the first 12 digits of the file's object id>_g<group>`). The
//! converter is `slvsketch.rs`.

use std::collections::{BTreeMap, HashMap};
use std::fs;

use serde_json::json;

use crate::cases;
use crate::github::{self, Blob};
use crate::slvsketch;
use crate::sources::Source;

/// A record of the file: what it adds, and its fields.
pub struct Record {
    pub kind: String,
    pub fields: HashMap<String, String>,
}

/// The records of a file, in order (a map's lines, `Group.remap={ … }`,
/// left out).
pub fn records(text: &str) -> Vec<Record> {
    let mut out = Vec::new();
    let mut fields = HashMap::new();
    let mut in_map = false;
    for line in text.lines() {
        let line = line.trim();
        if in_map {
            in_map = line != "}";
            continue;
        }
        if let Some((k, v)) = line.split_once('=') {
            if v == "{" {
                in_map = true;
            } else {
                fields.insert(k.to_string(), v.to_string());
            }
        } else if line.starts_with("Add") {
            out.push(Record {
                kind: line.to_string(),
                fields: std::mem::take(&mut fields),
            });
        }
    }
    out
}

impl Record {
    pub fn handle(&self, key: &str) -> u32 {
        (self.fields.get(key))
            .and_then(|v| u32::from_str_radix(v.trim(), 16).ok())
            .unwrap_or(0)
    }
    pub fn int(&self, key: &str) -> i64 {
        (self.fields.get(key))
            .and_then(|v| v.trim().parse().ok())
            .unwrap_or(0)
    }
}

/// SolveSpace's kinds of constraint, by number (`Constraint::Type`).
pub fn constraint_name(t: i64) -> &'static str {
    match t {
        20 => "POINTS_COINCIDENT",
        30 => "PT_PT_DISTANCE",
        31 => "PT_PLANE_DISTANCE",
        32 => "PT_LINE_DISTANCE",
        33 => "PT_FACE_DISTANCE",
        34 => "PROJ_PT_DISTANCE",
        41 => "PT_IN_PLANE",
        42 => "PT_ON_LINE",
        43 => "PT_ON_FACE",
        50 => "EQUAL_LENGTH_LINES",
        51 => "LENGTH_RATIO",
        52 => "EQ_LEN_PT_LINE_D",
        53 => "EQ_PT_LN_DISTANCES",
        54 => "EQUAL_ANGLE",
        55 => "EQUAL_LINE_ARC_LEN",
        56 => "LENGTH_DIFFERENCE",
        60 => "SYMMETRIC",
        61 => "SYMMETRIC_HORIZ",
        62 => "SYMMETRIC_VERT",
        63 => "SYMMETRIC_LINE",
        70 => "AT_MIDPOINT",
        80 => "HORIZONTAL",
        81 => "VERTICAL",
        90 => "DIAMETER",
        100 => "PT_ON_CIRCLE",
        110 => "SAME_ORIENTATION",
        120 => "ANGLE",
        121 => "PARALLEL",
        122 => "PERPENDICULAR",
        123 => "ARC_LINE_TANGENT",
        124 => "CUBIC_LINE_TANGENT",
        125 => "CURVE_CURVE_TANGENT",
        130 => "EQUAL_RADIUS",
        200 => "WHERE_DRAGGED",
        210 => "ARC_ARC_LEN_RATIO",
        211 => "ARC_LINE_LEN_RATIO",
        212 => "ARC_ARC_DIFFERENCE",
        213 => "ARC_LINE_DIFFERENCE",
        1000 => "COMMENT",
        _ => "?",
    }
}

/// SolveSpace's kinds of entity, by number (`Entity::Type`).
pub fn entity_name(t: i64) -> &'static str {
    match t {
        2000 => "POINT_IN_3D",
        2001 => "POINT_IN_2D",
        2010 => "POINT_N_TRANS",
        2011 => "POINT_N_ROT_TRANS",
        2012 => "POINT_N_COPY",
        2013 => "POINT_N_ROT_AA",
        2014 => "POINT_N_ROT_AXIS_TRANS",
        3000 => "NORMAL_IN_3D",
        3001 => "NORMAL_IN_2D",
        3010 => "NORMAL_N_COPY",
        3011 => "NORMAL_N_ROT",
        3012 => "NORMAL_N_ROT_AA",
        4000 => "DISTANCE",
        4001 => "DISTANCE_N_COPY",
        5000..=5006 => "FACE",
        10000 => "WORKPLANE",
        11000 => "LINE_SEGMENT",
        12000 => "CUBIC",
        12001 => "CUBIC_PERIODIC",
        13000 => "CIRCLE",
        14000 => "ARC_OF_CIRCLE",
        15000 => "TTF_TEXT",
        16000 => "IMAGE",
        _ => "?",
    }
}

/// SolveSpace's kinds of group, by number (`Group::Type`).
pub fn group_name(t: i64) -> &'static str {
    match t {
        5000 => "DRAWING_3D",
        5001 => "DRAWING_WORKPLANE",
        5100 => "EXTRUDE",
        5101 => "LATHE",
        5102 => "REVOLVE",
        5103 => "HELIX",
        5200 => "ROTATE",
        5201 => "TRANSLATE",
        5300 => "LINKED",
        _ => "?",
    }
}

/// Every model of `source` that is here, as `each(file, its text)`, until
/// `limit` (where there is one).
pub fn each_model(
    source: &Source,
    limit: Option<usize>,
    mut each: impl FnMut(&Blob, &str),
) -> Result<usize, String> {
    let blobs = github::tree(source)?;
    let mut done = 0;
    for blob in &blobs {
        if limit.is_some_and(|n| done >= n) {
            break;
        }
        let Ok(bytes) = fs::read(github::blob_path(source, blob)) else {
            continue;
        };
        each(blob, &String::from_utf8_lossy(&bytes));
        done += 1;
    }
    Ok(done)
}

fn bump(map: &mut BTreeMap<String, usize>, key: impl Into<String>) {
    *map.entry(key.into()).or_default() += 1;
}

/// The group an entity is of: one a request made is of the request's group,
/// one a group made (a workplane, a copy, a face) carries its group.
pub fn entity_group(h: u32, request_groups: &HashMap<u32, u32>) -> u32 {
    if h & 0x8000_0000 != 0 {
        (h >> 16) & 0x7fff
    } else {
        request_groups.get(&(h >> 16)).copied().unwrap_or(0)
    }
}

/// What the models hold: groups, entities and constraints by kind, in a
/// workplane or free in 3D, for reference.
pub fn census(source: &Source, limit: Option<usize>) -> Result<(), String> {
    let mut groups = BTreeMap::new();
    let mut entities = BTreeMap::new();
    let mut constraints = BTreeMap::new();
    let mut versions = BTreeMap::new();
    let models = each_model(source, limit, |blob, text| {
        let name = blob.path.rsplit('/').next().unwrap_or("");
        let version = name
            .trim_end_matches(".slvs")
            .rsplit('_')
            .next()
            .filter(|v| v.starts_with('v'))
            .unwrap_or("now");
        bump(&mut versions, version);
        let records = records(text);
        let mut request_groups = HashMap::new();
        for r in &records {
            match r.kind.as_str() {
                "AddGroup" => bump(&mut groups, group_name(r.int("Group.type"))),
                "AddRequest" => {
                    request_groups.insert(r.handle("Request.h.v"), r.handle("Request.group.v"));
                }
                "AddEntity" => {
                    let h = r.handle("Entity.h.v");
                    let g = entity_group(h, &request_groups);
                    let made = if h & 0x8000_0000 != 0 {
                        " (by a group)"
                    } else {
                        ""
                    };
                    bump(
                        &mut entities,
                        format!(
                            "{}{made}{}",
                            entity_name(r.int("Entity.type")),
                            if g == 1 { " #references" } else { "" }
                        ),
                    );
                }
                "AddConstraint" => {
                    let wp = r.handle("Constraint.workplane.v");
                    let mut label = format!(
                        "{} {}",
                        constraint_name(r.int("Constraint.type")),
                        if wp == 0 {
                            "free in 3D"
                        } else {
                            "in a workplane"
                        }
                    );
                    if r.int("Constraint.reference") != 0 {
                        label += ", for reference";
                    }
                    bump(&mut constraints, label);
                }
                _ => {}
            }
        }
    })?;
    println!("  {models} models");
    for (title, map) in [
        ("versions (by name)", &versions),
        ("groups", &groups),
        ("entities", &entities),
        ("constraints", &constraints),
    ] {
        println!("  {title}:");
        let mut rows: Vec<_> = map.iter().collect();
        rows.sort_by(|a, b| b.1.cmp(a.1));
        for (k, n) in rows {
            println!("    {n:>6}  {k}");
        }
    }
    Ok(())
}

/// A case's id: the file's and the group's.
pub fn case_id(blob: &Blob, group: u32) -> String {
    format!("{}_g{group}", &blob.sha[..12])
}

/// Converts the groups of the models that are here drawn by hand (in a
/// workplane, or in 3D) that have constraints: each one all of which is
/// converted, as a case, and a manifest of what was converted and why the
/// rest was not.
pub fn convert(source: &Source, limit: Option<usize>, files: bool) -> Result<(), String> {
    let dir = source.converted();
    let mut writer = cases::Writer::create(&dir, files)?;
    let mut counts: BTreeMap<String, usize> = BTreeMap::new();
    let mut left: BTreeMap<String, usize> = BTreeMap::new();
    let mut groups_n = 0usize;
    let mut failed = None;
    let read = each_model(source, limit, |blob, text| {
        let m = slvsketch::model(&records(text));
        for &(g, kind) in &m.groups {
            let cons = m
                .constraints
                .iter()
                .filter(|c| c.group == g && c.kind != 1000);
            if cons.count() == 0 {
                continue;
            }
            groups_n += 1;
            if !matches!(kind, 5000 | 5001) {
                bump(
                    &mut left,
                    format!("a group of a solid ({})", group_name(kind)),
                );
                continue;
            }
            let c = slvsketch::convert(&m, g);
            for (what, n) in &c.counts {
                *counts.entry(what.clone()).or_default() += n;
            }
            if let Some(why) = &c.left {
                bump(&mut left, why.clone());
                continue;
            }
            let Some(sketch) = c.sketch else { continue };
            let id = case_id(blob, g);
            let model = gcs::interchange::Model::Sketch {
                sketch: Box::new(sketch),
            };
            let more = json!({
                "entities": c.entities,
                "constraints": c.constraints,
                "size": c.size,
                "path": blob.path,
                "group": g,
            });
            if let Err(why) = writer.case(&id, "solvespace", &model, more) {
                failed.get_or_insert(why);
            }
        }
    })?;
    if let Some(why) = failed {
        return Err(why);
    }
    let written = writer.count;
    let generator = format!("cargo xtask corpus convert {}", source.name);
    writer.finish(&generator)?;
    let manifest = json!({
        "generator": generator,
        "source": source.title,
        "licence": source.licence,
        "attribution": source.attribution,
        "models": read,
        "groups": groups_n,
        "written": written,
        "counts": counts,
        "left_out": left,
    });
    let text = serde_json::to_string_pretty(&manifest).map_err(|e| e.to_string())? + "\n";
    fs::write(dir.join("manifest.json"), text).map_err(|e| format!("{}: {e}", dir.display()))?;
    let total = counts.get("constraints").copied().unwrap_or(0);
    let not = (counts.iter())
        .filter(|(k, _)| k.starts_with("not converted"))
        .map(|(_, n)| n)
        .sum::<usize>();
    println!(
        "  {read} models, {groups_n} groups with constraints, {written} written to {} ({} left out)",
        dir.display(),
        left.values().sum::<usize>()
    );
    println!(
        "  constraints (of the groups drawn in a workplane): {total}, converted {} ({:.4}), not {not}",
        total - not,
        (total - not) as f64 / total.max(1) as f64
    );
    for (what, n) in &counts {
        println!("    {n:>6}  {what}");
    }
    println!("  left out:");
    for (why, n) in &left {
        println!("    {n:>6}  {why}");
    }
    Ok(())
}

/// The model a case was converted from, as the file has it.
pub fn show(source: &Source, id: &str) -> Result<(), String> {
    let (file, _) = id
        .split_once('_')
        .ok_or_else(|| format!("{id}: an id is <file>_g<group>"))?;
    let blobs = github::tree(source)?;
    let blob = (blobs.iter())
        .find(|b| b.sha.starts_with(file))
        .ok_or_else(|| format!("{id}: no such file"))?;
    let bytes = fs::read(github::blob_path(source, blob)).map_err(|e| format!("{id}: {e}"))?;
    println!("{}", blob.path);
    println!("{}", String::from_utf8_lossy(&bytes));
    Ok(())
}
