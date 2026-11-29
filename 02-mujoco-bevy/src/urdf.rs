//! Just enough URDF to render: links -> visual (origin xyz/rpy, mesh filename, material colour).
//! Joints, inertia and collision are ignored on purpose: poses come from the physics side.

use bevy::prelude::*;
use std::collections::HashMap;

pub struct Visual {
    pub mesh: String, // path relative to the URDF directory
    pub origin: Transform,
    pub rgba: [f32; 4],
}

pub struct Link {
    pub name: String,
    pub visuals: Vec<Visual>,
}

fn floats(s: Option<&str>, n: usize) -> Vec<f32> {
    let v: Vec<f32> = s.unwrap_or("").split_whitespace().filter_map(|x| x.parse().ok()).collect();
    if v.len() == n { v } else { vec![0.0; n] }
}

fn rgba_of(node: roxmltree::Node) -> Option<[f32; 4]> {
    node.children().find(|c| c.has_tag_name("color")).map(|c| {
        let v = floats(c.attribute("rgba"), 4);
        [v[0], v[1], v[2], v[3]]
    })
}

pub fn parse(text: &str) -> Result<Vec<Link>, String> {
    let doc = roxmltree::Document::parse(text).map_err(|e| e.to_string())?;
    let robot = doc.root_element();
    // Top-level named materials, referenced by name inside <visual>.
    let mut materials: HashMap<String, [f32; 4]> = HashMap::new();
    for m in robot.children().filter(|c| c.has_tag_name("material")) {
        if let (Some(name), Some(c)) = (m.attribute("name"), rgba_of(m)) {
            materials.insert(name.to_string(), c);
        }
    }
    let mut links = Vec::new();
    for l in robot.children().filter(|c| c.has_tag_name("link")) {
        let name = l.attribute("name").unwrap_or("").to_string();
        let mut visuals = Vec::new();
        for v in l.children().filter(|c| c.has_tag_name("visual")) {
            let Some(mesh) = v
                .descendants()
                .find(|c| c.has_tag_name("mesh"))
                .and_then(|m| m.attribute("filename"))
            else {
                continue; // primitives (box/cylinder) are not used by the SO-101 visuals
            };
            let origin = v.children().find(|c| c.has_tag_name("origin"));
            let xyz = floats(origin.and_then(|o| o.attribute("xyz")), 3);
            let rpy = floats(origin.and_then(|o| o.attribute("rpy")), 3);
            // URDF rpy = fixed-axis roll(X), pitch(Y), yaw(Z)  ==  R = Rz(yaw) * Ry(pitch) * Rx(roll)
            let rot = Quat::from_euler(EulerRot::ZYX, rpy[2], rpy[1], rpy[0]);
            let rgba = v
                .children()
                .find(|c| c.has_tag_name("material"))
                .and_then(|m| rgba_of(m).or_else(|| m.attribute("name").and_then(|n| materials.get(n).copied())))
                .unwrap_or([0.7, 0.7, 0.7, 1.0]);
            let mesh = mesh.trim_start_matches("package://").to_string();
            visuals.push(Visual {
                mesh,
                origin: Transform::from_xyz(xyz[0], xyz[1], xyz[2]).with_rotation(rot),
                rgba,
            });
        }
        links.push(Link { name, visuals });
    }
    Ok(links)
}
