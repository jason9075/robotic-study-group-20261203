//! Demo 02 — SO-101 rendered by Bevy, posed by MuJoCo (or a recording) over `link-pose-v1`.
//!
//! RENDERING ONLY. There is no physics in this program: no rigid bodies, no collision, no joints,
//! no gravity, no kinematics. Every link and object transform comes verbatim from the newest UDP
//! packet. What this program owns: meshes (URDF visuals + STL), materials, lights, shadows,
//! camera, overlay.
//!
//! Frames: the packets are in the SPEC world frame (Z up, metres, quats [w,x,y,z]). Bevy is Y up.
//! Instead of converting every pose, all scene content hangs under one `WorldZUp` root entity
//! whose rotation (-90 deg about X) maps Z-up onto Bevy's Y-up. That root is the only place the
//! convention changes.
//!
//! Dressing (`--dressing sim2real`, the default when `assets/props/` exists): render-side set
//! dressing from `common/scene.yaml` `dressing:` (props, HDRI, oak desk, painted cube, "real"
//! webcam camera); see `dressing.rs`. Purely visual: the props are never in any packet and the
//! arm can never reach them (they sit outside the swept workspace by construction).

mod dressing;
mod net;
mod stl;
mod urdf;

use bevy::{
    app::ScheduleRunnerPlugin,
    camera::RenderTarget,
    input::mouse::{AccumulatedMouseMotion, AccumulatedMouseScroll, MouseScrollUnit},
    light::{CascadeShadowConfigBuilder, ShadowFilteringMethod},
    prelude::*,
    render::{
        render_resource::TextureFormat,
        view::screenshot::{Screenshot, ScreenshotCaptured, save_to_disk},
    },
    window::{ExitCondition, WindowResolution},
    winit::WinitPlugin,
};
use serde::Deserialize;
use std::collections::HashMap;
use std::f32::consts::FRAC_PI_2;
use std::path::{Path, PathBuf};
use std::sync::{
    Arc,
    atomic::{AtomicUsize, Ordering},
};
use std::time::{Duration, Instant};

// ---------------------------------------------------------------------------------------------
// command line

#[derive(Resource, Clone, Debug)]
struct Args {
    listen: String,
    urdf: PathBuf,
    scene: PathBuf,
    out_dir: PathBuf,
    offscreen: bool,
    width: u32,
    height: u32,
    /// take a screenshot when the stream's sim_time crosses each of these values
    shot_at: Vec<f64>,
    /// exit once all `shot_at` screenshots are written (verification runs)
    exit_when_done: bool,
    /// give up after this many wall seconds (verification runs); 0 = never
    timeout: f64,
    auto_orbit: bool,
    camera: String,
    /// "sim2real" | "bare"; None = sim2real when the props are downloaded, else bare
    dressing: Option<String>,
    overlay: bool,
    /// render-pipeline stage for the slides: wireframe | mesh | color | lighting | tonemap
    stage: Option<String>,
    repo_root: PathBuf,
}

fn parse_args() -> Args {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).parent().unwrap().to_path_buf();
    let mut a = Args {
        listen: "127.0.0.1:15700".into(),
        urdf: root.join("assets/so101/so101_new_calib.urdf"),
        scene: root.join("common/scene.yaml"),
        out_dir: root.join("out/02-mujoco-bevy"),
        offscreen: false,
        width: 1280,
        height: 720,
        shot_at: vec![],
        exit_when_done: false,
        timeout: 0.0,
        auto_orbit: false,
        camera: "overview".into(),
        dressing: None,
        overlay: true,
        stage: None,
        repo_root: root.clone(),
    };
    let mut it = std::env::args().skip(1);
    while let Some(k) = it.next() {
        let mut v = || it.next().unwrap_or_else(|| panic!("{k} needs a value"));
        match k.as_str() {
            "--listen" => a.listen = v(),
            "--urdf" => a.urdf = v().into(),
            "--scene" => a.scene = v().into(),
            "--out" => a.out_dir = v().into(),
            "--offscreen" => a.offscreen = true,
            "--size" => {
                let s = v();
                let (w, h) = s.split_once('x').expect("--size WxH");
                a.width = w.parse().unwrap();
                a.height = h.parse().unwrap();
            }
            "--shot-at" => a.shot_at = v().split(',').map(|x| x.trim().parse().expect("--shot-at t1,t2,...")).collect(),
            "--exit-when-done" => a.exit_when_done = true,
            "--timeout" => a.timeout = v().parse().unwrap(),
            "--auto-orbit" => a.auto_orbit = true,
            "--camera" => a.camera = v(),
            "--dressing" => {
                let d = v();
                assert!(d == "sim2real" || d == "bare", "--dressing sim2real|bare");
                a.dressing = Some(d);
            }
            "--no-overlay" => a.overlay = false,
            "--stage" => {
                let st = v();
                assert!(STAGES.contains(&st.as_str()), "--stage {}", STAGES.join("|"));
                a.stage = Some(st);
            }
            "-h" | "--help" => {
                println!(
                    "so101-bevy-viewer: render link-pose-v1 packets (no physics)\n\
                     --listen HOST:PORT   UDP address to bind (default 127.0.0.1:15700)\n\
                     --urdf PATH          robot description (visual meshes only)\n\
                     --scene PATH         common/scene.yaml (table, cube colour, place target)\n\
                     --out DIR            screenshots + stats.json (default out/02-mujoco-bevy)\n\
                     --offscreen          no window: render to an image (headless verification)\n\
                     --size WxH           resolution (default 1280x720)\n\
                     --shot-at t1,t2,..   screenshot when the stream's sim_time crosses each t\n\
                     --exit-when-done     exit after the last --shot-at screenshot\n\
                     --timeout S          exit with an error after S wall seconds\n\
                     --camera overview|closeup|jitter|real|gripper   initial view (real = the shared webcam,\n\
                                          gripper = the camera on the gripper, both SPEC)\n\
                     --dressing sim2real|bare   set dressing (default: sim2real if assets/props exists)\n\
                     --no-overlay         hide the text overlay (clean \"photo\" frames; H toggles)\n\
                     --stage S            show one render-pipeline stage: wireframe|mesh|color|lighting|tonemap\n\
                     --auto-orbit         slowly orbit (press O to toggle)"
                );
                std::process::exit(0);
            }
            other => panic!("unknown argument {other} (try --help)"),
        }
    }
    a
}

// ---------------------------------------------------------------------------------------------
// common/scene.yaml (only the parts a renderer needs)

#[derive(Deserialize, Clone)]
struct SceneYaml {
    table: TableYaml,
    cube: CubeYaml,
    place_target: TargetYaml,
}
#[derive(Deserialize, Clone)]
struct TableYaml {
    top_z: f32,
    center_xy: [f32; 2],
    size_xy: [f32; 2],
    thickness: f32,
}
#[derive(Deserialize, Clone)]
struct CubeYaml {
    name: String,
    size: f32,
    rgba: [f32; 4],
}
#[derive(Deserialize, Clone)]
struct TargetYaml {
    p: [f32; 3],
    rgba: [f32; 4],
}

// ---------------------------------------------------------------------------------------------
// components / resources

/// Root of all world content; rotates the SPEC Z-up frame into Bevy's Y-up frame.
#[derive(Component)]
struct WorldZUp;

/// A URDF link frame, posed only from packets.
#[derive(Component)]
struct LinkFrame(String);

/// An object from this renderer's own scene, matched by name against packet `objects`.
#[derive(Component)]
struct SceneObject {
    name: String,
    base_size: f32,
}

#[derive(Component)]
struct Overlay;

/// The overlay's background panel (H toggles it; `--no-overlay` starts hidden).
#[derive(Component)]
struct OverlayPanel;

/// What the dressing resolved to at startup (reported in stats.json and the overlay).
#[derive(Resource, Clone, Default)]
struct DressingInfo {
    mode: &'static str,
    props: usize,
    hdri: bool,
    missing: usize,
}

#[derive(Resource)]
struct Orbit {
    target: Vec3, // Bevy frame
    yaw: f32,
    pitch: f32,
    dist: f32,
    auto: bool,
    home: (Vec3, f32, f32, f32),
    /// the shared "real" webcam (fixed pose, own fov / clip planes); active while `in_real`
    real: RealCam,
    in_real: bool,
    /// the "gripper" camera riding on a URDF link (SPEC `dressing.gripper_camera`); active while `in_gripper`
    gripper: GripperCam,
    in_gripper: bool,
}

#[derive(Clone)]
struct GripperCam {
    link: String,
    mount: Transform, // in the link frame (SPEC, Z up); Bevy camera looks along its -Z, +Y up
    vfov: f32,
    near: f32,
    far: f32,
}

#[derive(Clone, Copy)]
struct RealCam {
    transform: Transform, // Bevy frame
    vfov: f32,
    near: f32,
    far: f32,
}

#[derive(Resource, Default)]
struct Stats {
    frames: u64,
    started: Option<Instant>,
    links_known: Vec<String>,
    links_seen: Vec<String>,
    unknown_links: Vec<String>,
    unknown_objects: Vec<String>,
    last_sim_time: Option<f64>,
    max_rate: f32,
    rate_samples: Vec<f32>,
}

#[derive(Resource)]
struct Shots {
    next: usize,
    requested: Vec<(f64, PathBuf)>,
    saved: Arc<AtomicUsize>,
    exit_at: Option<Instant>,
}

#[derive(Resource)]
struct OffscreenTarget(Handle<Image>);

/// SPEC world (Z up) point -> Bevy (Y up) point; matches the WorldZUp root rotation.
fn zup(v: Vec3) -> Vec3 {
    Vec3::new(v.x, v.z, -v.y)
}

/// vertical fov of the orbit cameras (overview / close-up), degrees
const ORBIT_FOV: f32 = 45.0;

/// close-up on the pick/place area (target, yaw, pitch, distance)
const CLOSEUP: (Vec3, f32, f32, f32) = (Vec3::new(0.2, 0.06, 0.0), 1.3, 0.38, 0.5);

fn srgba(c: [f32; 4]) -> Color {
    Color::srgba(c[0], c[1], c[2], c[3])
}

// ---------------------------------------------------------------------------------------------

fn main() {
    let args = parse_args();
    std::fs::create_dir_all(&args.out_dir).expect("create out dir");

    let rx = match net::Receiver::bind(&args.listen) {
        Ok(r) => r,
        Err(e) => {
            eprintln!("cannot bind UDP {}: {e} (is another renderer already listening?)", args.listen);
            std::process::exit(2);
        }
    };

    let mut app = App::new();
    let window_plugin = if args.offscreen {
        WindowPlugin { primary_window: None, exit_condition: ExitCondition::DontExit, ..default() }
    } else {
        WindowPlugin {
            primary_window: Some(Window {
                title: "02 - MuJoCo physics -> Bevy rendering (link-pose-v1)".into(),
                resolution: WindowResolution::new(args.width, args.height),
                ..default()
            }),
            ..default()
        }
    };
    // AssetServer paths (the dressing's glb props) are repo-relative
    let asset_plugin = AssetPlugin { file_path: args.repo_root.display().to_string(), ..default() };
    let mut defaults = DefaultPlugins.set(asset_plugin);
    if args.stage.as_deref() == Some("wireframe") {
        // line polygon mode is a native-only device feature; request it only when it is used
        defaults = defaults.set(bevy::render::RenderPlugin {
            render_creation: bevy::render::settings::WgpuSettings {
                features: bevy::render::render_resource::WgpuFeatures::POLYGON_MODE_LINE,
                ..default()
            }
            .into(),
            ..default()
        });
    }
    if args.offscreen {
        app.add_plugins(defaults.set(window_plugin).disable::<WinitPlugin>())
            .add_plugins(ScheduleRunnerPlugin::run_loop(Duration::from_secs_f64(1.0 / 60.0)));
    } else {
        app.add_plugins(defaults.set(window_plugin));
    }

    let shots = Shots {
        next: 0,
        requested: args
            .shot_at
            .iter()
            .enumerate()
            .map(|(i, t)| (*t, args.out_dir.join(format!("shot_{i:02}_t{t:05.2}.png"))))
            .collect(),
        saved: Arc::new(AtomicUsize::new(0)),
        exit_at: None,
    };

    if let Some(stage) = &args.stage {
        if stage == "wireframe" {
            app.add_plugins(bevy::pbr::wireframe::WireframePlugin::default()).insert_resource(
                bevy::pbr::wireframe::WireframeConfig {
                    global: true,
                    default_color: Color::srgb(0.18, 0.2, 0.25),
                    ..default()
                },
            );
        }
        app.insert_resource(StageState { name: stage.clone(), ..default() })
            .add_systems(Update, apply_stage.before(take_scheduled_shots));
    }
    app.insert_resource(ClearColor(Color::srgb(0.11, 0.12, 0.14)))
        .insert_resource(GlobalAmbientLight { color: Color::WHITE, brightness: 250.0, ..default() })
        .insert_resource(rx)
        .insert_resource(shots)
        .insert_resource(Stats { started: Some(Instant::now()), ..default() })
        .insert_resource(args)
        .add_systems(Startup, setup)
        .add_systems(
            Update,
            (
                receive_and_apply,
                take_scheduled_shots,
                orbit_camera,
                keyboard,
                update_overlay,
                finish,
            )
                .chain(),
        )
        .run();
}

// ---------------------------------------------------------------------------------------------

fn setup(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut images: ResMut<Assets<Image>>,
    asset_server: Res<AssetServer>,
    args: Res<Args>,
    mut stats: ResMut<Stats>,
) {
    let scene_text =
        std::fs::read_to_string(&args.scene).unwrap_or_else(|e| panic!("{}: {e}", args.scene.display()));
    let scene: SceneYaml = serde_yaml::from_str(&scene_text).expect("parse scene.yaml");
    let dressing_yaml = dressing::parse(&scene_text);
    let real = real_camera(dressing_yaml.as_ref().map(|d| &d.camera));
    let gripper = gripper_camera(dressing_yaml.as_ref().and_then(|d| d.gripper_camera.as_ref()));
    let dress = resolve_dressing(&args, dressing_yaml);
    let mut info = DressingInfo { mode: if dress.is_some() { "sim2real" } else { "bare" }, ..default() };

    let world = commands
        .spawn((WorldZUp, Transform::from_rotation(Quat::from_rotation_x(-FRAC_PI_2)), Visibility::default()))
        .id();

    // --- table (static scenery; the physics side owns its own table) ---
    let t = &scene.table;
    if let Some(d) = &dress {
        spawn_desk(&mut commands, world, d, t.top_z, &mut meshes, &mut materials, &mut images);
    } else {
        let wood = materials.add(StandardMaterial {
            base_color: Color::srgb(0.55, 0.42, 0.30),
            perceptual_roughness: 0.7,
            ..default()
        });
        let top = commands
            .spawn((
                Mesh3d(meshes.add(Cuboid::new(t.size_xy[0], t.size_xy[1], t.thickness))),
                MeshMaterial3d(wood.clone()),
                Transform::from_xyz(t.center_xy[0], t.center_xy[1], t.top_z - t.thickness / 2.0),
            ))
            .id();
        commands.entity(world).add_child(top);
        let leg_h = 0.72;
        let leg = meshes.add(Cuboid::new(0.04, 0.04, leg_h));
        for (sx, sy) in [(-1.0, -1.0), (-1.0, 1.0), (1.0, -1.0), (1.0, 1.0)] {
            let x = t.center_xy[0] + sx * (t.size_xy[0] / 2.0 - 0.04);
            let y = t.center_xy[1] + sy * (t.size_xy[1] / 2.0 - 0.04);
            let e = commands
                .spawn((
                    Mesh3d(leg.clone()),
                    MeshMaterial3d(wood.clone()),
                    Transform::from_xyz(x, y, t.top_z - t.thickness - leg_h / 2.0),
                ))
                .id();
            commands.entity(world).add_child(e);
        }
        let floor = commands
            .spawn((
                Mesh3d(meshes.add(Cuboid::new(6.0, 6.0, 0.01))),
                MeshMaterial3d(materials.add(StandardMaterial {
                    base_color: Color::srgb(0.32, 0.33, 0.36),
                    perceptual_roughness: 0.95,
                    ..default()
                })),
                Transform::from_xyz(t.center_xy[0], t.center_xy[1], t.top_z - t.thickness - leg_h - 0.005),
            ))
            .id();
        commands.entity(world).add_child(floor);
    }

    // --- place-target marker: purely visual, translucent, no collision anywhere ---
    let pt = &scene.place_target;
    let marker = commands
        .spawn((
            Mesh3d(meshes.add(Cuboid::new(scene.cube.size + 0.006, scene.cube.size + 0.006, 0.0006))),
            MeshMaterial3d(materials.add(StandardMaterial {
                base_color: srgba([pt.rgba[0], pt.rgba[1], pt.rgba[2], pt.rgba[3].max(0.6)]),
                alpha_mode: AlphaMode::Blend,
                unlit: true,
                ..default()
            })),
            Transform::from_xyz(pt.p[0], pt.p[1], t.top_z + 0.0004),
            bevy::light::NotShadowCaster,
        ))
        .id();
    commands.entity(world).add_child(marker);
    if dress.is_some() {
        // dressed: a square of coloured masking tape around the target instead of a glowing
        // decal (what a real lab would put on the desk); the translucent fill stays faint
        commands.entity(marker).insert(Visibility::Hidden);
        let tape = materials.add(StandardMaterial {
            base_color: Color::srgb(pt.rgba[0] * 0.8 + 0.1, pt.rgba[1] * 0.8 + 0.1, pt.rgba[2] * 0.8 + 0.1),
            perceptual_roughness: 0.85,
            ..default()
        });
        let (half, w, th) = ((scene.cube.size + 0.016) / 2.0, 0.006, 0.0003);
        for (dx, dy, sx, sy) in [
            (0.0, half, 2.0 * half + w, w),
            (0.0, -half, 2.0 * half + w, w),
            (half, 0.0, w, 2.0 * half - w),
            (-half, 0.0, w, 2.0 * half - w),
        ] {
            let e = commands
                .spawn((
                    Mesh3d(meshes.add(Cuboid::new(sx, sy, th))),
                    MeshMaterial3d(tape.clone()),
                    Transform::from_xyz(pt.p[0] + dx, pt.p[1] + dy, t.top_z + th / 2.0),
                    bevy::light::NotShadowCaster,
                ))
                .id();
            commands.entity(world).add_child(e);
        }
    }

    // --- cube: exists in this renderer's scene; drawn only while a packet carries "cube" ---
    let cube_mat = match &dress {
        Some(d) => cube_material(d, &mut images),
        None => StandardMaterial { base_color: srgba(scene.cube.rgba), perceptual_roughness: 0.5, ..default() },
    };
    let cube_mesh = Mesh::from(Cuboid::new(1.0, 1.0, 1.0)).with_generated_tangents().expect("cube tangents");
    let mesh = meshes.add(cube_mesh);
    let material = materials.add(cube_mat);
    #[derive(Deserialize)]
    struct WallLayout {
        blocks: HashMap<String, [f32; 3]>,
    }
    let wall: WallLayout = serde_yaml::from_str(include_str!("../../common/wall.yaml")).expect("parse wall.yaml");
    let extra_blocks = wall.blocks.into_keys().filter(|name| name != "cube");
    for name in std::iter::once(scene.cube.name.clone()).chain(extra_blocks) {
        let cube = commands
            .spawn((
                Mesh3d(mesh.clone()),
                MeshMaterial3d(material.clone()),
                Transform::from_scale(Vec3::splat(scene.cube.size)),
                Visibility::Hidden,
                SceneObject { name, base_size: scene.cube.size },
            ))
            .id();
        commands.entity(world).add_child(cube);
    }

    // --- ragdoll parts of the failure-mode scene (common/failures.yaml), drawn only while a packet
    // carries them; the packet's per-object size gives each box its shape ---
    #[derive(Deserialize)]
    struct FailurePart {
        name: String,
    }
    #[derive(Deserialize)]
    struct FailureDoll {
        prefix: String,
        rgba: [f32; 4],
    }
    #[derive(Deserialize)]
    struct Ragdoll {
        parts: Vec<FailurePart>,
        dolls: Vec<FailureDoll>,
    }
    #[derive(Deserialize)]
    struct Failures {
        ragdoll: Ragdoll,
    }
    let failures: Failures =
        serde_yaml::from_str(include_str!("../../common/failures.yaml")).expect("parse failures.yaml");
    for doll in &failures.ragdoll.dolls {
        let material = materials.add(StandardMaterial {
            base_color: srgba(doll.rgba),
            perceptual_roughness: 0.6,
            ..default()
        });
        for part in &failures.ragdoll.parts {
            let e = commands
                .spawn((
                    Mesh3d(mesh.clone()),
                    MeshMaterial3d(material.clone()),
                    Transform::default(),
                    Visibility::Hidden,
                    SceneObject { name: format!("{}_{}", doll.prefix, part.name), base_size: 0.01 },
                ))
                .id();
            commands.entity(world).add_child(e);
        }
    }

    // --- robot: one entity per URDF link, visual meshes as children with the URDF visual origin ---
    let urdf_dir = args.urdf.parent().unwrap().to_path_buf();
    let links = urdf::parse(
        &std::fs::read_to_string(&args.urdf).unwrap_or_else(|e| panic!("{}: {e}", args.urdf.display())),
    )
    .expect("parse URDF");
    let mut mesh_cache: HashMap<String, Handle<Mesh>> = HashMap::new();
    let mut mat_cache: HashMap<String, Handle<StandardMaterial>> = HashMap::new();
    let mut n_vis = 0;
    for link in &links {
        let le = commands
            .spawn((LinkFrame(link.name.clone()), Transform::default(), Visibility::Hidden))
            .id();
        commands.entity(world).add_child(le);
        for v in &link.visuals {
            let mesh = mesh_cache
                .entry(v.mesh.clone())
                .or_insert_with(|| {
                    let m = stl::load_stl(&urdf_dir.join(&v.mesh)).expect("load STL");
                    meshes.add(m)
                })
                .clone();
            let key = format!("{:?}", v.rgba);
            let dark = v.rgba[0] < 0.3;
            let mat = mat_cache
                .entry(key)
                .or_insert_with(|| {
                    materials.add(StandardMaterial {
                        base_color: srgba(v.rgba),
                        // printed PLA is matte; the STS3215 servo housings are slightly glossy plastic
                        perceptual_roughness: if dark { 0.35 } else { 0.6 },
                        reflectance: if dark { 0.5 } else { 0.3 },
                        ..default()
                    })
                })
                .clone();
            let ve = commands.spawn((Mesh3d(mesh), MeshMaterial3d(mat), v.origin)).id();
            commands.entity(le).add_child(ve);
            n_vis += 1;
        }
    }
    stats.links_known = links.iter().map(|l| l.name.clone()).collect();
    info!(
        "URDF {}: {} links, {} visuals, {} distinct STL meshes",
        args.urdf.display(),
        links.len(),
        n_vis,
        mesh_cache.len()
    );

    // --- dressing props: glTF scenes (Y up) posed in the Z-up world; purely visual ---
    if let Some(d) = &dress {
        for (p, rel) in &d.props {
            let pose = commands
                .spawn((
                    Name::new(p.name.clone()),
                    Transform {
                        translation: Vec3::from(p.p),
                        rotation: Quat::from_xyzw(p.q[1], p.q[2], p.q[3], p.q[0]).normalize(),
                        scale: Vec3::splat(p.scale),
                    },
                    Visibility::default(),
                ))
                .id();
            // glTF (x, y, z) -> prop frame (x, -z, y): +90 deg about X (SPEC coordinate rule)
            let gltf = commands
                .spawn((
                    bevy::world_serialization::WorldAssetRoot(
                        asset_server.load(bevy::gltf::GltfAssetLabel::Scene(0).from_asset(rel.clone())),
                    ),
                    Transform::from_rotation(Quat::from_rotation_x(FRAC_PI_2)),
                ))
                .id();
            commands.entity(pose).add_child(gltf);
            commands.entity(world).add_child(pose);
        }
        info.props = d.props.len();
        info.missing = d.missing.len();
    }

    // --- lights: dressed = HDRI image-based lighting + one key light; else the original rig ---
    let env = dress.as_ref().and_then(|d| environment(d, &mut images));
    info.hdri = env.is_some();
    if let (Some(d), Some(_)) = (&dress, &env) {
        let k = &d.yaml.key_light;
        commands.spawn((
            DirectionalLight {
                illuminance: k.illuminance_lux,
                color: Color::srgb(k.color_srgb[0], k.color_srgb[1], k.color_srgb[2]),
                shadow_maps_enabled: true,
                contact_shadows_enabled: true,
                ..default()
            },
            Transform::default().looking_to(zup(Vec3::from(k.direction)), Vec3::Y),
            CascadeShadowConfigBuilder {
                num_cascades: 3,
                minimum_distance: 0.05,
                first_cascade_far_bound: 1.0,
                maximum_distance: 6.0,
                ..default()
            }
            .build(),
        ));
        commands.insert_resource(GlobalAmbientLight::NONE);
    } else {
        commands.spawn((
            DirectionalLight { illuminance: 9000.0, shadow_maps_enabled: true, ..default() },
            // from front-left-above in the Z-up world
            Transform::from_translation(zup(Vec3::new(0.6, 0.5, 1.2))).looking_at(Vec3::ZERO, Vec3::Y),
            CascadeShadowConfigBuilder {
                num_cascades: 2,
                minimum_distance: 0.05,
                first_cascade_far_bound: 0.9,
                maximum_distance: 4.0,
                ..default()
            }
            .build(),
        ));
        commands.spawn((
            PointLight { intensity: 40_000.0, range: 5.0, shadow_maps_enabled: false, ..default() },
            Transform::from_translation(zup(Vec3::new(-0.4, -0.6, 0.8))),
        ));
    }

    // --- camera ---
    let (target, yaw, pitch, dist) = match args.camera.as_str() {
        // yaw 0 looks along world +y from the -y side; yaw ~1 = from the front-right, like 01's camera
        "closeup" => CLOSEUP,
        // the two toy ragdolls of the failure-mode jitter scene (common/failures.yaml)
        "jitter" => (zup(Vec3::new(0.25, 0.0, 0.0)), 1.5, 0.75, 0.36),
        _ => (zup(Vec3::new(0.13, 0.0, 0.09)), 1.0, 0.5, 0.78),
    };
    commands.insert_resource(Orbit {
        target,
        yaw,
        pitch,
        dist,
        auto: args.auto_orbit,
        home: (target, yaw, pitch, dist),
        real,
        in_real: args.camera == "real",
        gripper,
        in_gripper: args.camera == "gripper",
    });
    let mut offscreen = None;
    let mut cam = commands.spawn((
        Camera3d::default(),
        Projection::Perspective(PerspectiveProjection { fov: 45f32.to_radians(), near: 0.01, ..default() }),
        Msaa::Sample4,
        ShadowFilteringMethod::Gaussian,
        bevy::camera::ShadowLodOrigin, // offscreen camera has no window; tell the light LOD where we look from
        Transform::default(),
    ));
    if args.offscreen {
        let image = Image::new_target_texture(
            args.width,
            args.height,
            TextureFormat::Rgba8Unorm,
            Some(TextureFormat::Rgba8UnormSrgb),
        );
        let handle = images.add(image);
        cam.insert(RenderTarget::Image(handle.clone().into()));
        offscreen = Some(handle);
    }
    if let Some((cubemap, nits, show_bg)) = &env {
        // physically based look: HDR target, fixed indoor exposure (deterministic frames), SSAO +
        // screen-space contact shadows (both need MSAA off; TAA does the anti-aliasing)
        cam.insert((
            bevy::camera::Hdr,
            bevy::camera::Exposure { ev100: DRESSED_EV100 },
            Msaa::Off,
            bevy::anti_alias::taa::TemporalAntiAliasing::default(),
            bevy::pbr::ScreenSpaceAmbientOcclusion {
                quality_level: bevy::pbr::ScreenSpaceAmbientOcclusionQualityLevel::High,
                radius: 0.12,
                constant_object_thickness: 0.05,
                ..default()
            },
            bevy::pbr::ContactShadows { length: 0.06, thickness: 0.01, ..default() },
            bevy::light::GeneratedEnvironmentMapLight {
                environment_map: cubemap.clone(),
                intensity: *nits,
                ..default()
            },
        ));
        if *show_bg {
            cam.insert(bevy::light::Skybox { image: Some(cubemap.clone()), brightness: *nits, ..default() });
        }
    }
    let cam = cam.id();
    if let Some(h) = offscreen {
        commands.insert_resource(OffscreenTarget(h));
    }

    // --- overlay: make "who does what" visible on screen ---
    commands
        .spawn((
            Node {
                position_type: PositionType::Absolute,
                top: px(12),
                left: px(12),
                padding: UiRect::all(px(10)),
                ..default()
            },
            BackgroundColor(Color::srgba(0.0, 0.0, 0.0, 0.6)),
            UiTargetCamera(cam),
            OverlayPanel,
            if args.overlay { Visibility::Inherited } else { Visibility::Hidden },
        ))
        .with_child((
            Text::new("waiting for link-pose-v1 ..."),
            TextFont { font_size: FontSize::Px(17.0), ..default() },
            TextColor(Color::srgb(0.9, 0.95, 1.0)),
            Overlay,
        ));
    if !args.offscreen {
        commands.spawn((
            Node { position_type: PositionType::Absolute, bottom: px(8), left: px(12), ..default() },
            UiTargetCamera(cam),
            Text::new("L-drag orbit | R-drag pan | wheel zoom | O auto-orbit | R reset | C close-up | V real webcam | G gripper cam | H overlay | P screenshot | Esc quit"),
            TextFont { font_size: FontSize::Px(13.0), ..default() },
            TextColor(Color::srgba(1.0, 1.0, 1.0, 0.6)),
            OverlayPanel,
            if args.overlay { Visibility::Inherited } else { Visibility::Hidden },
        ));
    }
    commands.insert_resource(info);
}

// ---------------------------------------------------------------------------------------------
// dressing helpers (see dressing.rs and common/SPEC.md "Dressing (sim2real)")

/// Fixed camera exposure for the dressed scene (EV100). With the 2000 lux key light a ~0.7-albedo
/// desk lands mid-grey, like a webcam's auto exposure would put it.
const DRESSED_EV100: f32 = 9.0;
/// The HDRI is scaled so that, at `hdri.intensity` = 1, it alone puts this many lux on the desk
/// (horizontal illuminance from the upper hemisphere): a typical office level (SPEC camera note).
/// HDR files carry relative radiance; this is the one Bevy-side calibration constant.
const HDRI_DESK_LUX: f32 = 500.0;
/// Cubemap face size for the HDRI (power of two; the GPU prefilters it for IBL).
const HDRI_FACE_PX: u32 = 1024;

/// The shared "real" webcam (SPEC `dressing.camera`); needs no assets. Defaults mirror the SPEC
/// numbers in case scene.yaml has no dressing section.
fn real_camera(c: Option<&dressing::CameraYaml>) -> RealCam {
    let (pos, at, vfov, near, far) = match c {
        Some(c) => (Vec3::from(c.position), Vec3::from(c.look_at), c.vfov_rad(), c.near, c.far),
        None => (Vec3::new(1.05, -0.38, 0.55), Vec3::new(0.1, 0.0, 0.06), 43.0f32.to_radians(), 0.05, 20.0),
    };
    RealCam { transform: Transform::from_translation(zup(pos)).looking_at(zup(at), Vec3::Y), vfov, near, far }
}

/// The "gripper" camera (SPEC `dressing.gripper_camera`), fixed in a URDF link frame; defaults
/// mirror the SPEC numbers in case scene.yaml has none.
fn gripper_camera(c: Option<&dressing::GripperCameraYaml>) -> GripperCam {
    let (link, pos, fwd, up, vfov, near, far) = match c {
        Some(c) => (
            c.link.clone(),
            Vec3::from(c.position),
            Vec3::from(c.forward),
            Vec3::from(c.up),
            c.vfov_rad(),
            c.near,
            c.far,
        ),
        None => (
            "gripper_link".to_string(),
            Vec3::new(-0.008, 0.055, 0.0),
            Vec3::new(0.0, -0.35, -1.0),
            Vec3::Y,
            70.0f32.to_radians(),
            0.01,
            20.0,
        ),
    };
    GripperCam { link, mount: Transform::from_translation(pos).looking_to(fwd, up), vfov, near, far }
}

/// Decide sim2real vs bare and print the ONE dressing log line (SPEC fallback rule).
fn resolve_dressing(args: &Args, yaml: Option<dressing::DressingYaml>) -> Option<dressing::Dressing> {
    if args.dressing.as_deref() == Some("bare") {
        info!("dressing: bare (--dressing bare)");
        return None;
    }
    let Some(yaml) = yaml else {
        warn!("dressing: common/scene.yaml has no dressing section; using the bare scene");
        return None;
    };
    let rel_root = yaml.assets_root.clone();
    let d = dressing::Dressing::resolve(yaml, &args.repo_root);
    if !d.root.is_dir() && args.dressing.is_none() {
        warn!("dressing: {rel_root} missing (run 'just props'); using the bare scene");
        return None;
    }
    if d.missing.is_empty() {
        info!("dressing: sim2real ({} props, HDRI, desk + cube textures from {rel_root})", d.props.len());
    } else {
        warn!(
            "dressing: sim2real with {} file(s) missing under {rel_root} (run 'just props'); skipped: {}",
            d.missing.len(),
            d.missing.join(", ")
        );
    }
    Some(d)
}

fn tex(images: &mut Assets<Image>, t: Option<dressing::Texture>) -> (Option<Handle<Image>>, f32) {
    match t {
        Some(t) => (Some(images.add(t.image)), t.mean_g),
        None => (None, 0.0),
    }
}

/// The dressed desk: oak-veneer top (world-metre UVs) + steel legs + floor at -height.
fn spawn_desk(
    commands: &mut Commands,
    world: Entity,
    d: &dressing::Dressing,
    top_z: f32,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
    images: &mut Assets<Image>,
) {
    let tv = &d.yaml.table_visual;
    let (diff, _) = tex(images, dressing::load_texture(&d.texture(&tv.texture, "diff"), true, None));
    let (nor, _) = tex(images, dressing::load_texture(&d.texture(&tv.texture, "nor_gl"), false, None));
    let (arm, _) = tex(images, dressing::load_texture(&d.texture(&tv.texture, "arm"), false, None));
    let c = tv.base_color_srgb;
    let oak = materials.add(StandardMaterial {
        base_color: if diff.is_some() { Color::WHITE } else { Color::srgb(c[0], c[1], c[2]) },
        base_color_texture: diff,
        normal_map_texture: nor,
        // arm = AO (R), roughness (G), metal (B): the factors multiply the map
        perceptual_roughness: if arm.is_some() { 1.0 } else { tv.roughness },
        metallic: 0.0,
        metallic_roughness_texture: arm.clone(),
        occlusion_texture: arm,
        reflectance: 0.5,
        ..default()
    });
    let size = Vec3::new(tv.size_xy[0], tv.size_xy[1], tv.thickness);
    let center = Vec3::new(tv.center_xy[0], tv.center_xy[1], top_z - tv.thickness / 2.0);
    let top = commands
        .spawn((
            Mesh3d(meshes.add(dressing::world_uv_box(size, center, tv.texture.tile_size_m))),
            MeshMaterial3d(oak),
            Transform::from_translation(center),
        ))
        .id();
    commands.entity(world).add_child(top);

    let steel = materials.add(StandardMaterial {
        base_color: Color::srgb(0.12, 0.12, 0.13),
        metallic: 0.9,
        perceptual_roughness: 0.4,
        ..default()
    });
    let leg_h = tv.height - tv.thickness;
    let leg = meshes.add(Cuboid::new(0.05, 0.05, leg_h));
    for (sx, sy) in [(-1.0, -1.0), (-1.0, 1.0), (1.0, -1.0), (1.0, 1.0)] {
        let x = tv.center_xy[0] + sx * (tv.size_xy[0] / 2.0 - 0.06);
        let y = tv.center_xy[1] + sy * (tv.size_xy[1] / 2.0 - 0.06);
        let e = commands
            .spawn((Mesh3d(leg.clone()), MeshMaterial3d(steel.clone()), Transform::from_xyz(x, y, top_z - tv.thickness - leg_h / 2.0)))
            .id();
        commands.entity(world).add_child(e);
    }
    // With the HDRI as backdrop its own (photographed) floor reads far better than a flat plane.
    if d.hdri.is_some() && d.yaml.hdri.show_background {
        return;
    }
    let floor = commands
        .spawn((
            Mesh3d(meshes.add(Cuboid::new(8.0, 8.0, 0.01))),
            MeshMaterial3d(materials.add(StandardMaterial {
                base_color: Color::srgb(0.36, 0.36, 0.37),
                perceptual_roughness: 0.85,
                ..default()
            })),
            Transform::from_xyz(tv.center_xy[0], tv.center_xy[1], top_z - tv.height - 0.005),
        ))
        .id();
    commands.entity(world).add_child(floor);
}

/// Red-painted wooden cube: paint colour + wood-grain normal/roughness maps, one tile per face.
fn cube_material(d: &dressing::Dressing, images: &mut Assets<Image>) -> StandardMaterial {
    let cm = &d.yaml.cube_material;
    let t = &cm.texture;
    let (nor, _) =
        tex(images, dressing::load_texture(&d.texture(t, "nor_gl"), false, Some(t.normal_strength.unwrap_or(1.0))));
    let (rough, mean) = tex(images, dressing::load_texture(&d.texture(t, "rough"), false, None));
    let c = cm.base_color_srgb;
    StandardMaterial {
        base_color: Color::srgb(c[0], c[1], c[2]),
        // the grain modulates roughness around the paint's mean value
        perceptual_roughness: if rough.is_some() { (cm.roughness / mean.max(0.05)).min(1.0) } else { cm.roughness },
        metallic: cm.metallic,
        metallic_roughness_texture: rough,
        normal_map_texture: nor,
        clearcoat: cm.clearcoat,
        clearcoat_perceptual_roughness: 0.3,
        ..default()
    }
}

/// HDRI -> (cubemap, luminance scale in cd/m2 per HDR unit, show as background).
fn environment(d: &dressing::Dressing, images: &mut Assets<Image>) -> Option<(Handle<Image>, f32, bool)> {
    let path = d.hdri.as_ref()?;
    let t0 = Instant::now();
    let cm = dressing::load_hdri_cubemap(path, HDRI_FACE_PX, d.yaml.hdri.yaw_deg)?;
    let nits = d.yaml.hdri.intensity * HDRI_DESK_LUX / cm.e_up.max(1e-6);
    info!(
        "HDRI {} -> {}px cubemap in {:.2} s; unscaled desk illuminance {:.3} units -> scale {:.0} cd/m2 per unit",
        path.display(),
        HDRI_FACE_PX,
        t0.elapsed().as_secs_f32(),
        cm.e_up,
        nits
    );
    Some((images.add(cm.image), nits, d.yaml.hdri.show_background))
}

// ---------------------------------------------------------------------------------------------

/// Drain UDP; copy the newest packet's poses onto the entities. This is the whole "simulation".
fn receive_and_apply(
    mut rx: ResMut<net::Receiver>,
    mut stats: ResMut<Stats>,
    mut links: Query<(&LinkFrame, &mut Transform, &mut Visibility), Without<SceneObject>>,
    mut objects: Query<(&SceneObject, &mut Transform, &mut Visibility), Without<LinkFrame>>,
) {
    rx.poll();
    stats.frames += 1;
    if !rx.fresh {
        return;
    }
    rx.fresh = false;
    let Some(pkt) = rx.latest.clone() else { return };
    let rate = rx.rate();
    if rx.first_rx.is_some_and(|t| t.elapsed() > Duration::from_secs(2)) {
        stats.max_rate = stats.max_rate.max(rate);
        stats.rate_samples.push(rate);
    }

    for (lf, mut tf, mut vis) in &mut links {
        if let Some(p) = pkt.links.get(&lf.0) {
            *tf = p.transform();
            *vis = Visibility::Inherited;
            if !stats.links_seen.contains(&lf.0) {
                stats.links_seen.push(lf.0.clone());
            }
        }
    }
    for name in pkt.links.keys() {
        if !stats.links_known.contains(name) && !stats.unknown_links.contains(name) {
            warn!("packet link {name:?} is not in the URDF; ignored");
            stats.unknown_links.push(name.clone());
        }
    }
    // Objects: draw only those that exist in OUR scene, matched by name (SPEC). Absent -> hidden.
    for (so, mut tf, mut vis) in &mut objects {
        match pkt.objects.get(&so.name) {
            Some(o) => {
                let mut t = o.pose().transform();
                let s = o.size.map(|s| Vec3::new(s[0] as f32, s[1] as f32, s[2] as f32));
                t.scale = s.unwrap_or(Vec3::splat(so.base_size));
                *tf = t;
                *vis = Visibility::Inherited;
            }
            None => *vis = Visibility::Hidden,
        }
    }
    for name in pkt.objects.keys() {
        if !objects.iter().any(|(so, _, _)| &so.name == name) && !stats.unknown_objects.contains(name) {
            info!("packet object {name:?} has no counterpart in this renderer's scene; not drawn");
            stats.unknown_objects.push(name.clone());
        }
    }
}

/// Screenshot when the stream's sim_time crosses each requested time (works for mid-stream starts
/// and looping publishers: a shot fires on the first crossing actually observed).
fn take_scheduled_shots(
    mut commands: Commands,
    rx: Res<net::Receiver>,
    mut shots: ResMut<Shots>,
    mut stats: ResMut<Stats>,
    off: Option<Res<OffscreenTarget>>,
) {
    let Some(pkt) = rx.latest.as_ref() else { return };
    let now = pkt.sim_time;
    let prev = stats.last_sim_time.replace(now);
    let Some(prev) = prev else { return };
    // Every threshold crossed since the last frame is served by ONE capture of this frame: two
    // Screenshot entities on the same target in one frame lose one of the images (seen when a
    // dressed frame takes longer than the 1/30 s shot spacing of `just video`).
    let mut paths = vec![];
    while shots.next < shots.requested.len() {
        let (t, path) = shots.requested[shots.next].clone();
        if !(prev < t && now >= t) {
            break;
        }
        info!("screenshot at sim_time {now:.3} -> {}", path.display());
        paths.push(path);
        shots.next += 1;
    }
    if paths.is_empty() {
        return;
    }
    let n = paths.len();
    let saved = shots.saved.clone();
    let shot = match &off {
        Some(o) => Screenshot::image(o.0.clone()),
        None => Screenshot::primary_window(),
    };
    let mut e = commands.spawn(shot);
    for path in paths {
        e.observe(save_to_disk(path));
    }
    e.observe(move |_: On<ScreenshotCaptured>| {
        saved.fetch_add(n, Ordering::SeqCst);
    });
}

fn orbit_camera(
    mut orbit: ResMut<Orbit>,
    buttons: Option<Res<ButtonInput<MouseButton>>>,
    motion: Option<Res<AccumulatedMouseMotion>>,
    scroll: Option<Res<AccumulatedMouseScroll>>,
    time: Res<Time>,
    mut cam: Query<(&mut Transform, &mut Projection), With<Camera3d>>,
    links: Query<(&LinkFrame, &Transform), Without<Camera3d>>,
    root: Query<&Transform, (With<WorldZUp>, Without<Camera3d>)>,
) {
    if orbit.in_gripper {
        // rides on the link: world = Z-up root * link pose (from the last packet) * mount
        let g = &orbit.gripper;
        let (Ok(root), Some((_, link))) = (root.single(), links.iter().find(|(l, _)| l.0 == g.link)) else {
            return;
        };
        let world = root.mul_transform(*link).mul_transform(g.mount);
        for (mut tf, mut proj) in &mut cam {
            *tf = world;
            if let Projection::Perspective(p) = proj.as_mut() {
                (p.fov, p.near, p.far) = (g.vfov, g.near, g.far);
            }
        }
        return;
    }
    if orbit.in_real {
        // the shared webcam: fixed pose and lens, mouse ignored (R / C / V leave it)
        let r = orbit.real;
        for (mut tf, mut proj) in &mut cam {
            *tf = r.transform;
            if let Projection::Perspective(p) = proj.as_mut() {
                (p.fov, p.near, p.far) = (r.vfov, r.near, r.far);
            }
        }
        return;
    }
    if let (Some(b), Some(m)) = (buttons.as_ref(), motion.as_ref()) {
        if b.pressed(MouseButton::Left) {
            orbit.yaw -= m.delta.x * 0.006;
            orbit.pitch = (orbit.pitch + m.delta.y * 0.006).clamp(-0.2, 1.5);
        }
        if b.pressed(MouseButton::Right) || b.pressed(MouseButton::Middle) {
            let rot = Quat::from_euler(EulerRot::YXZ, orbit.yaw, -orbit.pitch, 0.0);
            let k = orbit.dist * 0.0015;
            let d = rot * Vec3::new(-m.delta.x * k, m.delta.y * k, 0.0);
            orbit.target += d;
        }
    }
    if let Some(s) = scroll.as_ref() {
        let dy = match s.unit {
            MouseScrollUnit::Line => s.delta.y,
            MouseScrollUnit::Pixel => s.delta.y / 40.0,
        };
        orbit.dist = (orbit.dist * (1.0 - dy * 0.1)).clamp(0.15, 4.0);
    }
    if orbit.auto {
        orbit.yaw += time.delta_secs() * 0.15;
    }
    let rot = Quat::from_euler(EulerRot::YXZ, orbit.yaw, -orbit.pitch, 0.0);
    for (mut tf, mut proj) in &mut cam {
        tf.translation = orbit.target + rot * Vec3::new(0.0, 0.0, orbit.dist);
        tf.look_at(orbit.target, Vec3::Y);
        if let Projection::Perspective(p) = proj.as_mut() {
            (p.fov, p.near, p.far) = (ORBIT_FOV.to_radians(), 0.01, 1000.0);
        }
    }
}

fn keyboard(
    mut commands: Commands,
    keys: Option<Res<ButtonInput<KeyCode>>>,
    mut orbit: ResMut<Orbit>,
    args: Res<Args>,
    mut panels: Query<&mut Visibility, With<OverlayPanel>>,
    mut n: Local<u32>,
    mut exit: MessageWriter<AppExit>,
) {
    let Some(keys) = keys else { return };
    if keys.just_pressed(KeyCode::KeyO) {
        orbit.auto = !orbit.auto;
    }
    if keys.just_pressed(KeyCode::KeyR) {
        (orbit.target, orbit.yaw, orbit.pitch, orbit.dist) = orbit.home;
        orbit.in_real = false;
        orbit.in_gripper = false;
    }
    if keys.just_pressed(KeyCode::KeyC) {
        (orbit.target, orbit.yaw, orbit.pitch, orbit.dist) = CLOSEUP;
        orbit.in_real = false;
        orbit.in_gripper = false;
    }
    if keys.just_pressed(KeyCode::KeyV) {
        orbit.in_real = !orbit.in_real;
        orbit.in_gripper = false;
    }
    if keys.just_pressed(KeyCode::KeyG) {
        orbit.in_gripper = !orbit.in_gripper;
        orbit.in_real = false;
    }
    if keys.just_pressed(KeyCode::KeyH) {
        for mut v in &mut panels {
            *v = if *v == Visibility::Hidden { Visibility::Inherited } else { Visibility::Hidden };
        }
    }
    if keys.just_pressed(KeyCode::KeyP) || keys.just_pressed(KeyCode::F12) {
        let path = args.out_dir.join(format!("manual_{:03}.png", *n));
        *n += 1;
        info!("screenshot -> {}", path.display());
        commands.spawn(Screenshot::primary_window()).observe(save_to_disk(path));
    }
    if keys.just_pressed(KeyCode::Escape) {
        exit.write(AppExit::Success);
    }
}

fn update_overlay(
    rx: Res<net::Receiver>,
    stats: Res<Stats>,
    info: Res<DressingInfo>,
    orbit: Res<Orbit>,
    time: Res<Time>,
    mut fps: Local<f32>,
    mut text: Query<&mut Text, With<Overlay>>,
) {
    let dt = time.delta_secs().max(1e-4);
    *fps = if *fps == 0.0 { 1.0 / dt } else { *fps * 0.95 + 0.05 / dt };
    let Ok(mut text) = text.single_mut() else { return };
    let dress = match info.mode {
        "sim2real" => format!(
            "sim2real ({} visual props{}{})",
            info.props,
            if info.hdri { ", HDRI" } else { "" },
            if info.missing > 0 { format!(", {} missing", info.missing) } else { String::new() }
        ),
        _ => "bare".to_string(),
    };
    let cam = if orbit.in_gripper {
        "gripper (SPEC)"
    } else if orbit.in_real {
        "real (webcam, SPEC)"
    } else {
        "orbit"
    };
    let header = format!("RENDERER  Bevy 0.20.1 (wgpu) - zero physics\nscene     {dress}   camera {cam}\n");
    let s = match rx.latest.as_ref() {
        None => format!(
            "{header}PHYSICS   (none yet)\nwaiting for link-pose-v1 on udp://{}\nrender    {:.0} fps",
            rx.addr, *fps
        ),
        Some(p) => {
            let age = rx.age().unwrap_or_default().as_secs_f32();
            let state = if age > 1.0 { format!("  STALE {age:.1}s (last pose held)") } else { String::new() };
            let objs: Vec<&str> = p.objects.keys().map(|s| s.as_str()).collect();
            format!(
                "{header}PHYSICS   source = {}{}\nseq       {}\nsim_time  {:.3} s\nrate      {:.0} pkt/s  (udp://{})\nlinks     {}/{}   objects: {}\nrender    {:.0} fps",
                p.source,
                state,
                p.seq,
                p.sim_time,
                rx.rate(),
                rx.addr,
                p.links.keys().filter(|k| stats.links_known.contains(k)).count(),
                stats.links_known.len(),
                if objs.is_empty() { "-".to_string() } else { objs.join(", ") },
                *fps
            )
        }
    };
    text.0 = s;
}

/// Verification runs: write stats.json and exit when all screenshots are on disk (or on timeout).
fn finish(
    mut shots: ResMut<Shots>,
    rx: Res<net::Receiver>,
    stats: Res<Stats>,
    args: Res<Args>,
    info: Res<DressingInfo>,
    orbit: Res<Orbit>,
    mut exit: MessageWriter<AppExit>,
) {
    let all = !shots.requested.is_empty() && shots.saved.load(Ordering::SeqCst) >= shots.requested.len();
    let timed_out = args.timeout > 0.0 && stats.started.is_some_and(|t| t.elapsed().as_secs_f64() > args.timeout);
    if !(args.exit_when_done && all) && !timed_out {
        return;
    }
    // let the PNG writes settle for a few frames
    let exit_at = *shots.exit_at.get_or_insert(Instant::now() + Duration::from_millis(300));
    if Instant::now() < exit_at {
        return;
    }
    let mean_rate = if stats.rate_samples.is_empty() {
        0.0
    } else {
        stats.rate_samples.iter().sum::<f32>() / stats.rate_samples.len() as f32
    };
    let wall = stats.started.map(|t| t.elapsed().as_secs_f64()).unwrap_or(0.0);
    let last = rx.latest.as_ref();
    let report = serde_json::json!({
        "renderer": "bevy 0.20.1",
        "physics_in_renderer": false,
        "dressing": info.mode,
        "dressing_props": info.props,
        "dressing_hdri": info.hdri,
        "dressing_missing_files": info.missing,
        "camera": if orbit.in_gripper { "gripper" } else if orbit.in_real { "real" } else { args.camera.as_str() },
        "mode": if args.offscreen { "offscreen" } else { "window" },
        "listen": rx.addr,
        "source": last.map(|p| p.source.clone()),
        "packets_received": rx.total,
        "packets_malformed": rx.bad,
        "packets_wrong_schema": rx.wrong_schema,
        "last_seq": last.map(|p| p.seq),
        "last_sim_time": last.map(|p| p.sim_time),
        "mean_rate_pkt_s": mean_rate,
        "max_rate_pkt_s": stats.max_rate,
        "frames_rendered": stats.frames,
        "wall_seconds": wall,
        "mean_fps": stats.frames as f64 / wall.max(1e-6),
        "urdf_links": stats.links_known,
        "links_seen_in_packets": stats.links_seen,
        "unknown_links": stats.unknown_links,
        "objects_not_in_scene": stats.unknown_objects,
        "screenshots": shots.requested.iter().map(|(t, p)| serde_json::json!({"sim_time": t, "path": p})).collect::<Vec<_>>(),
        "screenshots_saved": shots.saved.load(Ordering::SeqCst),
        "timed_out": timed_out && !all,
    });
    let path = args.out_dir.join("stats.json");
    std::fs::write(&path, serde_json::to_string_pretty(&report).unwrap()).ok();
    info!("wrote {}", path.display());
    if timed_out && !all {
        error!("timeout: {}/{} screenshots", shots.saved.load(Ordering::SeqCst), shots.requested.len());
        exit.write(AppExit::error());
    } else {
        exit.write(AppExit::Success);
    }
}

// ---------------------------------------------------------------------------------------------
// render-pipeline stages (`--stage`, for the slides): the same dressed scene, cut off after one
// stage of the pipeline. Materials of glTF props arrive late, so every frame rewrites the ones not
// seen yet.

/// extra exposure (stops) for the lighting / tonemap stages
const STAGE_EXTRA_STOPS: f32 = 1.5;

const STAGES: [&str; 5] = ["wireframe", "mesh", "color", "lighting", "tonemap"];

#[derive(Resource, Default)]
struct StageState {
    name: String,
    done: std::collections::HashSet<AssetId<StandardMaterial>>,
    camera_done: bool,
}

fn apply_stage(
    mut commands: Commands,
    mut state: ResMut<StageState>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    cameras: Query<Entity, With<Camera3d>>,
    mut lights: Query<&mut DirectionalLight>,
    mut points: Query<&mut PointLight>,
) {
    use bevy::render::view::Tonemapping;
    let stage = state.name.clone();
    let flat = matches!(stage.as_str(), "wireframe" | "mesh" | "color");
    if !state.camera_done {
        for cam in &cameras {
            let mut e = commands.entity(cam);
            if flat {
                // no environment: plain background, no image-based lighting, no screen-space effects
                e.remove::<bevy::light::Skybox>()
                    .remove::<bevy::light::GeneratedEnvironmentMapLight>()
                    .remove::<bevy::pbr::ScreenSpaceAmbientOcclusion>()
                    .remove::<bevy::pbr::ContactShadows>();
            }
            // up to "lighting" the HDR values go to the display unmapped (clipped)
            if !flat {
                // lighting / tonemap: the same exposure, opened up so that the HDR highlights the tone
                // map has to compress are visible (the normal dressed frame uses DRESSED_EV100)
                e.insert(bevy::camera::Exposure { ev100: DRESSED_EV100 - STAGE_EXTRA_STOPS });
            }
            if stage == "tonemap" {
                e.insert(Tonemapping::default());
            } else {
                e.insert((Tonemapping::None, bevy::render::view::DebandDither::Disabled));
            }
            state.camera_done = true;
        }
        let bg = match stage.as_str() {
            "wireframe" => Color::srgb(0.97, 0.97, 0.98),
            "mesh" => Color::srgb(0.55, 0.57, 0.6),
            _ => Color::srgb(0.85, 0.86, 0.88),
        };
        if flat {
            commands.insert_resource(ClearColor(bg));
        }
        if stage == "mesh" {
            // geometry only: a plain grey clay lit by the key light and some ambient, no shadows
            commands.insert_resource(GlobalAmbientLight { color: Color::WHITE, brightness: 600.0, ..default() });
        }
    }
    if stage == "mesh" {
        for mut l in &mut lights {
            l.shadow_maps_enabled = false;
            l.contact_shadows_enabled = false;
        }
        for mut l in &mut points {
            l.shadow_maps_enabled = false;
        }
    }
    if !flat {
        return;
    }
    let ids: Vec<_> = materials.ids().filter(|id| !state.done.contains(id)).collect();
    for id in ids {
        state.done.insert(id);
        let Some(mut m) = materials.get_mut(id) else { continue };
        let keep_alpha = m.base_color.alpha();
        match stage.as_str() {
            "wireframe" => {
                // faces in the background colour hide the back edges; only the lines remain
                m.base_color = Color::srgb(0.97, 0.97, 0.98);
                m.base_color_texture = None;
                m.unlit = true;
            }
            "mesh" => {
                m.base_color = Color::srgb(0.75, 0.75, 0.75);
                m.base_color_texture = None;
                m.metallic = 0.0;
                m.perceptual_roughness = 0.8;
                m.emissive = LinearRgba::BLACK;
            }
            _ => {
                // colour: albedo (base colour x texture) straight to the screen, no lighting
                m.unlit = true;
            }
        }
        m.base_color.set_alpha(keep_alpha);
        m.normal_map_texture = None;
    }
}
