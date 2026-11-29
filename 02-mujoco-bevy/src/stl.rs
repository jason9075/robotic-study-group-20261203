//! Minimal STL reader (binary + ASCII) -> Bevy `Mesh`.
//!
//! Why our own loader: Bevy has no built-in STL support and the SO-101 meshes are plain binary STL in
//! metres. Reading them at startup (instead of converting to glTF at build time) keeps the URDF +
//! STL folder the single source of truth: nothing derived has to be regenerated or committed.
//! Normals are per-facet (flat shading), which suits 3D-printed parts.

use bevy::{
    asset::RenderAssetUsages,
    mesh::{Indices, Mesh, PrimitiveTopology},
};
use std::path::Path;

pub fn load_stl(path: &Path) -> Result<Mesh, String> {
    let bytes = std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let tris = if is_binary(&bytes) { parse_binary(&bytes)? } else { parse_ascii(&bytes)? };
    if tris.is_empty() {
        return Err(format!("{}: no triangles", path.display()));
    }
    let mut pos = Vec::with_capacity(tris.len() * 3);
    let mut nrm = Vec::with_capacity(tris.len() * 3);
    for t in &tris {
        let [a, b, c] = *t;
        let n = cross(sub(b, a), sub(c, a));
        let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
        let n = if len > 0.0 { [n[0] / len, n[1] / len, n[2] / len] } else { [0.0, 0.0, 1.0] };
        for v in [a, b, c] {
            pos.push(v);
            nrm.push(n);
        }
    }
    let idx: Vec<u32> = (0..pos.len() as u32).collect();
    let mut mesh = Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::RENDER_WORLD);
    mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, pos);
    mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, nrm);
    mesh.insert_indices(Indices::U32(idx));
    Ok(mesh)
}

type V = [f32; 3];
fn sub(a: V, b: V) -> V { [a[0] - b[0], a[1] - b[1], a[2] - b[2]] }
fn cross(a: V, b: V) -> V {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

fn is_binary(b: &[u8]) -> bool {
    if b.len() < 84 {
        return false;
    }
    let n = u32::from_le_bytes([b[80], b[81], b[82], b[83]]) as usize;
    // Binary files have an exact size; ASCII ones start with "solid" (some binaries do too).
    b.len() == 84 + n * 50
}

fn parse_binary(b: &[u8]) -> Result<Vec<[V; 3]>, String> {
    let n = u32::from_le_bytes([b[80], b[81], b[82], b[83]]) as usize;
    let f = |o: usize| f32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]]);
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        let o = 84 + i * 50 + 12; // skip the stored normal, recompute it from the winding
        let v = |k: usize| [f(o + k * 12), f(o + k * 12 + 4), f(o + k * 12 + 8)];
        out.push([v(0), v(1), v(2)]);
    }
    Ok(out)
}

fn parse_ascii(b: &[u8]) -> Result<Vec<[V; 3]>, String> {
    let s = std::str::from_utf8(b).map_err(|e| e.to_string())?;
    let mut verts = Vec::new();
    for line in s.lines() {
        let mut it = line.split_whitespace();
        if it.next() == Some("vertex") {
            let v: Vec<f32> = it.filter_map(|x| x.parse().ok()).collect();
            if v.len() != 3 {
                return Err(format!("bad vertex line: {line}"));
            }
            verts.push([v[0], v[1], v[2]]);
        }
    }
    Ok(verts.chunks_exact(3).map(|c| [c[0], c[1], c[2]]).collect())
}
