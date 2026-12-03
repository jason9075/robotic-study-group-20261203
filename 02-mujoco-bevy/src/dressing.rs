//! Sim2real set dressing (`common/scene.yaml` -> `dressing:`; see common/SPEC.md "Dressing").
//!
//! Visual only: tabletop props (glTF), an equirectangular HDRI turned into a cubemap for the
//! skybox + image-based lighting, a textured oak desk top, a painted-wood material for the cube
//! and the shared "real" webcam camera. Nothing here touches poses: the physics side never knows.
//!
//! Every asset is optional. `Dressing::load` checks which files exist and reports what is missing
//! in exactly ONE log line; callers skip what is absent (SPEC fallback rule).

use bevy::{
    asset::RenderAssetUsages,
    image::{ImageAddressMode, ImageFilterMode, ImageSampler, ImageSamplerDescriptor},
    mesh::VertexAttributeValues,
    prelude::*,
    render::render_resource::{Extent3d, TextureDimension, TextureFormat, TextureViewDescriptor, TextureViewDimension},
};
use serde::Deserialize;
use std::path::{Path, PathBuf};

// ---------------------------------------------------------------------------------------------
// YAML (only the keys this renderer uses; serde ignores the rest)

#[derive(Deserialize, Clone, Debug)]
pub struct DressingYaml {
    pub assets_root: String,
    pub props: Vec<PropYaml>,
    pub hdri: HdriYaml,
    pub key_light: KeyLightYaml,
    pub table_visual: TableVisualYaml,
    pub cube_material: CubeMaterialYaml,
    pub camera: CameraYaml,
    #[serde(default)]
    pub gripper_camera: Option<GripperCameraYaml>,
}
#[derive(Deserialize, Clone, Debug)]
pub struct PropYaml {
    pub name: String,
    pub asset: String,
    pub p: [f32; 3],
    pub q: [f32; 4],
    pub scale: f32,
}
#[derive(Deserialize, Clone, Debug)]
pub struct HdriYaml {
    pub file: String,
    pub intensity: f32,
    pub yaw_deg: f32,
    pub show_background: bool,
}
#[derive(Deserialize, Clone, Debug)]
pub struct KeyLightYaml {
    pub direction: [f32; 3],
    pub illuminance_lux: f32,
    pub color_srgb: [f32; 3],
}
#[derive(Deserialize, Clone, Debug)]
pub struct TextureRef {
    pub id: String,
    pub dir: String,
    #[serde(default)]
    pub tile_size_m: f32,
    #[serde(default)]
    pub normal_strength: Option<f32>,
}
#[derive(Deserialize, Clone, Debug)]
pub struct TableVisualYaml {
    pub center_xy: [f32; 2],
    pub size_xy: [f32; 2],
    pub thickness: f32,
    pub height: f32,
    pub texture: TextureRef,
    pub roughness: f32,
    pub base_color_srgb: [f32; 3],
}
#[derive(Deserialize, Clone, Debug)]
pub struct CubeMaterialYaml {
    pub base_color_srgb: [f32; 3],
    pub roughness: f32,
    pub metallic: f32,
    pub clearcoat: f32,
    pub texture: TextureRef,
}
/// SPEC `dressing.gripper_camera`: a camera fixed in a URDF link frame.
#[derive(Deserialize, Clone, Debug)]
pub struct GripperCameraYaml {
    pub link: String,
    pub resolution: [u32; 2],
    pub hfov_deg: f32,
    pub position: [f32; 3],
    pub forward: [f32; 3],
    pub up: [f32; 3],
    pub near: f32,
    pub far: f32,
}
#[derive(Deserialize, Clone, Debug)]
pub struct CameraYaml {
    pub resolution: [u32; 2],
    pub hfov_deg: f32,
    pub position: [f32; 3],
    pub look_at: [f32; 3],
    pub near: f32,
    pub far: f32,
}
impl CameraYaml {
    /// Bevy's PerspectiveProjection takes the VERTICAL fov: 2 atan(tan(hfov/2) * h / w) = 43.0 deg.
    pub fn vfov_rad(&self) -> f32 {
        vfov_rad(self.resolution, self.hfov_deg)
    }
}
impl GripperCameraYaml {
    pub fn vfov_rad(&self) -> f32 {
        vfov_rad(self.resolution, self.hfov_deg)
    }
}
/// vertical fov (rad) of a pinhole camera from its horizontal fov (deg) and image size
pub fn vfov_rad(resolution: [u32; 2], hfov_deg: f32) -> f32 {
    let (w, h) = (resolution[0] as f32, resolution[1] as f32);
    2.0 * ((hfov_deg.to_radians() / 2.0).tan() * h / w).atan()
}

#[derive(Deserialize)]
struct SceneWithDressing {
    dressing: Option<DressingYaml>,
}

/// Parse only the `dressing:` section; `None` if the scene file has none.
pub fn parse(scene_text: &str) -> Option<DressingYaml> {
    match serde_yaml::from_str::<SceneWithDressing>(scene_text) {
        Ok(s) => s.dressing,
        Err(e) => {
            warn!("dressing: cannot parse the dressing section ({e}); using the bare scene");
            None
        }
    }
}

// ---------------------------------------------------------------------------------------------
// asset presence

/// The dressing with every path resolved and checked once at startup.
pub struct Dressing {
    pub yaml: DressingYaml,
    pub root: PathBuf,
    /// props whose glb exists: (prop, repo-relative asset path for the AssetServer)
    pub props: Vec<(PropYaml, String)>,
    pub hdri: Option<PathBuf>,
    pub missing: Vec<String>,
}

impl Dressing {
    pub fn resolve(yaml: DressingYaml, repo_root: &Path) -> Self {
        let root = repo_root.join(&yaml.assets_root);
        let mut missing = vec![];
        let mut props = vec![];
        for p in &yaml.props {
            let rel = format!("{}/{}", yaml.assets_root.trim_end_matches('/'), p.asset);
            if repo_root.join(&rel).is_file() {
                props.push((p.clone(), rel));
            } else {
                missing.push(p.asset.clone());
            }
        }
        let hdri = root.join(&yaml.hdri.file);
        let hdri = if hdri.is_file() {
            Some(hdri)
        } else {
            missing.push(yaml.hdri.file.clone());
            None
        };
        let used = [
            (&yaml.table_visual.texture, &["diff", "nor_gl", "arm"][..]),
            (&yaml.cube_material.texture, &["nor_gl", "rough"][..]),
        ];
        for (t, kinds) in used {
            for kind in kinds {
                let f = texture_path(&root, t, kind);
                if !f.is_file() {
                    missing.push(f.strip_prefix(&root).unwrap_or(&f).display().to_string());
                }
            }
        }
        Dressing { yaml, root, props, hdri, missing }
    }

    pub fn texture(&self, t: &TextureRef, kind: &str) -> PathBuf {
        texture_path(&self.root, t, kind)
    }
}

fn texture_path(root: &Path, t: &TextureRef, kind: &str) -> PathBuf {
    root.join(&t.dir).join(format!("{}_{kind}_1k.jpg", t.id))
}

// ---------------------------------------------------------------------------------------------
// textures: decoded synchronously (so a missing/broken file is simply `None`), with a CPU mip
// chain and a repeating anisotropic sampler (loaded JPEGs have no mips; a grazing desk top would
// shimmer without them).

pub struct Texture {
    pub image: Image,
    /// mean of the green channel in [0, 1] (the roughness channel of `rough` / `arm` maps)
    pub mean_g: f32,
}

/// `srgb`: colour data (base colour) vs linear data (normal, roughness, AO).
/// `flatten`: normal maps only, blend toward the flat normal (strength 1 = unchanged).
pub fn load_texture(path: &Path, srgb: bool, flatten: Option<f32>) -> Option<Texture> {
    let img = image::open(path).ok()?.to_rgba8();
    let (w, h) = img.dimensions();
    let mut base = img.into_raw();
    if let Some(s) = flatten {
        for px in base.chunks_exact_mut(4) {
            // n = s * n_map + (1 - s) * (0, 0, 1), renormalised, re-encoded to [0, 255]
            let mut n = Vec3::new(px[0] as f32 / 127.5 - 1.0, px[1] as f32 / 127.5 - 1.0, px[2] as f32 / 127.5 - 1.0);
            n = (n * s + Vec3::Z * (1.0 - s)).normalize_or(Vec3::Z);
            px[0] = ((n.x + 1.0) * 127.5).round() as u8;
            px[1] = ((n.y + 1.0) * 127.5).round() as u8;
            px[2] = ((n.z + 1.0) * 127.5).round() as u8;
        }
    }
    let mean_g = base.chunks_exact(4).map(|p| p[1] as f64).sum::<f64>() / (w as f64 * h as f64) / 255.0;

    // box-filter mip chain (in linear light for sRGB data)
    let to_lin = |c: u8| -> f32 {
        let c = c as f32 / 255.0;
        if srgb { if c <= 0.04045 { c / 12.92 } else { ((c + 0.055) / 1.055).powf(2.4) } } else { c }
    };
    let to_byte = |c: f32| -> u8 {
        let c = if srgb { if c <= 0.0031308 { c * 12.92 } else { 1.055 * c.powf(1.0 / 2.4) - 0.055 } } else { c };
        (c.clamp(0.0, 1.0) * 255.0).round() as u8
    };
    let mut data = base.clone();
    let mut level = base;
    let (mut lw, mut lh) = (w, h);
    let mut mips = 1;
    while lw > 1 || lh > 1 {
        let (nw, nh) = ((lw / 2).max(1), (lh / 2).max(1));
        let mut next = vec![0u8; (nw * nh * 4) as usize];
        for y in 0..nh {
            for x in 0..nw {
                for c in 0..4 {
                    let mut acc = 0.0;
                    for (dx, dy) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
                        let sx = (2 * x + dx).min(lw - 1);
                        let sy = (2 * y + dy).min(lh - 1);
                        let v = level[((sy * lw + sx) * 4 + c) as usize];
                        acc += if c == 3 { v as f32 / 255.0 } else { to_lin(v) };
                    }
                    acc /= 4.0;
                    next[((y * nw + x) * 4 + c) as usize] =
                        if c == 3 { (acc * 255.0).round() as u8 } else { to_byte(acc) };
                }
            }
        }
        data.extend_from_slice(&next);
        level = next;
        (lw, lh) = (nw, nh);
        mips += 1;
    }

    let format = if srgb { TextureFormat::Rgba8UnormSrgb } else { TextureFormat::Rgba8Unorm };
    let mut image = Image::new_uninit(
        Extent3d { width: w, height: h, depth_or_array_layers: 1 },
        TextureDimension::D2,
        format,
        RenderAssetUsages::RENDER_WORLD,
    );
    image.data = Some(data);
    image.texture_descriptor.mip_level_count = mips;
    image.sampler = ImageSampler::Descriptor(ImageSamplerDescriptor {
        address_mode_u: ImageAddressMode::Repeat,
        address_mode_v: ImageAddressMode::Repeat,
        mag_filter: ImageFilterMode::Linear,
        min_filter: ImageFilterMode::Linear,
        mipmap_filter: ImageFilterMode::Linear,
        anisotropy_clamp: 16,
        ..default()
    });
    Some(Texture { image, mean_g: mean_g as f32 })
}

// ---------------------------------------------------------------------------------------------
// HDRI: equirectangular .hdr -> Rgba16Float cubemap (CPU, once at startup)

pub struct Cubemap {
    pub image: Image,
    /// illuminance on an upward-facing surface from the unscaled HDRI, in HDR radiance units * sr
    /// (E = integral of L cos(theta) over the upper hemisphere)
    pub e_up: f32,
}

/// Convert the equirectangular HDR at `path` to a `face`-px cubemap in Bevy's convention.
///
/// Conventions: the HDRI uses Blender's equirect mapping in the Z-up world (u = 0.5 looks along
/// world -X, u grows toward +Y; v = 0 is straight up); `yaw_deg` rotates the environment about
/// world Z. Bevy samples cubemaps with (x, y, -z) of the Bevy (Y-up) direction, and our Bevy frame
/// is world (x, y, z) -> (x, z, -y); so cube texel direction d maps to world (d.x, d.z, d.y).
pub fn load_hdri_cubemap(path: &Path, face: u32, yaw_deg: f32) -> Option<Cubemap> {
    let img = image::open(path).ok()?.to_rgb32f();
    let (w, h) = img.dimensions();
    let px = img.into_raw();
    let sample = |x: f32, y: f32| -> Vec3 {
        // bilinear, wrap in x, clamp in y
        let x = x - 0.5;
        let y = (y - 0.5).clamp(0.0, h as f32 - 1.0);
        let (x0, y0) = (x.floor(), y.floor());
        let (fx, fy) = (x - x0, y - y0);
        let get = |xi: i64, yi: i64| -> Vec3 {
            let xi = xi.rem_euclid(w as i64) as usize;
            let yi = yi.clamp(0, h as i64 - 1) as usize;
            let i = (yi * w as usize + xi) * 3;
            Vec3::new(px[i], px[i + 1], px[i + 2])
        };
        let (x0, y0) = (x0 as i64, y0 as i64);
        get(x0, y0).lerp(get(x0 + 1, y0), fx).lerp(get(x0, y0 + 1).lerp(get(x0 + 1, y0 + 1), fx), fy)
    };
    let (sy, cy) = (-yaw_deg.to_radians()).sin_cos();
    let n = face as usize;
    let mut data = Vec::with_capacity(n * n * 6 * 8);
    let mut e_up = 0.0f64;
    let texel = 2.0 / face as f32;
    for f in 0..6 {
        for j in 0..n {
            for i in 0..n {
                let u = (i as f32 + 0.5) * texel - 1.0;
                let v = (j as f32 + 0.5) * texel - 1.0;
                // standard cube face layout (+X, -X, +Y, -Y, +Z, -Z), v pointing down the rows
                let d = match f {
                    0 => Vec3::new(1.0, -v, -u),
                    1 => Vec3::new(-1.0, -v, u),
                    2 => Vec3::new(u, 1.0, v),
                    3 => Vec3::new(u, -1.0, -v),
                    4 => Vec3::new(u, -v, 1.0),
                    _ => Vec3::new(-u, -v, -1.0),
                };
                let solid_angle = texel * texel / d.length_squared().powf(1.5);
                let dn = d.normalize();
                let wd = Vec3::new(dn.x, dn.z, dn.y); // world, Z up
                // environment yaw: look up the un-rotated direction R(-yaw) * wd
                let wx = cy * wd.x - sy * wd.y;
                let wy = sy * wd.x + cy * wd.y;
                let uu = wy.atan2(-wx) / std::f32::consts::TAU + 0.5;
                let vv = wd.z.clamp(-1.0, 1.0).acos() / std::f32::consts::PI;
                let c = sample(uu * w as f32, vv * h as f32);
                if wd.z > 0.0 {
                    e_up += (c.dot(Vec3::new(0.2126, 0.7152, 0.0722)) * wd.z * solid_angle) as f64;
                }
                for ch in [c.x, c.y, c.z, 1.0] {
                    data.extend_from_slice(&half::f16::from_f32(ch.min(60000.0)).to_le_bytes());
                }
            }
        }
    }
    let mut image = Image::new(
        Extent3d { width: face, height: face, depth_or_array_layers: 6 },
        TextureDimension::D2,
        data,
        TextureFormat::Rgba16Float,
        RenderAssetUsages::RENDER_WORLD,
    );
    image.texture_view_descriptor =
        Some(TextureViewDescriptor { dimension: Some(TextureViewDimension::Cube), ..default() });
    Some(Cubemap { image, e_up: e_up as f32 })
}

// ---------------------------------------------------------------------------------------------
// meshes

/// A box (Z-up world frame, centred at `center`) whose UVs are WORLD metres / `tile`: the wood
/// grain keeps its real-world scale on every face instead of stretching 0..1 across the desk.
pub fn world_uv_box(size: Vec3, center: Vec3, tile: f32) -> Mesh {
    let mut mesh = Mesh::from(Cuboid::new(size.x, size.y, size.z));
    let pos: Vec<[f32; 3]> = match mesh.attribute(Mesh::ATTRIBUTE_POSITION) {
        Some(VertexAttributeValues::Float32x3(p)) => p.clone(),
        _ => unreachable!("Cuboid has positions"),
    };
    let nrm: Vec<[f32; 3]> = match mesh.attribute(Mesh::ATTRIBUTE_NORMAL) {
        Some(VertexAttributeValues::Float32x3(n)) => n.clone(),
        _ => unreachable!("Cuboid has normals"),
    };
    let tile = tile.max(1e-3);
    let uv: Vec<[f32; 2]> = pos
        .iter()
        .zip(&nrm)
        .map(|(p, n)| {
            let w = Vec3::from(*p) + center;
            let (a, b) = if n[2].abs() > 0.5 {
                (w.x, w.y)
            } else if n[0].abs() > 0.5 {
                (w.y, w.z)
            } else {
                (w.x, w.z)
            };
            [a / tile, b / tile]
        })
        .collect();
    mesh.insert_attribute(Mesh::ATTRIBUTE_UV_0, uv);
    mesh.with_generated_tangents().expect("box tangents")
}
