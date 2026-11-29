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
                     --camera overview|closeup   initial view\n\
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

#[derive(Resource)]
struct Orbit {
    target: Vec3, // Bevy frame
    yaw: f32,
    pitch: f32,
    dist: f32,
    auto: bool,
    home: (Vec3, f32, f32, f32),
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
    if args.offscreen {
        app.add_plugins(DefaultPlugins.set(window_plugin).disable::<WinitPlugin>())
            .add_plugins(ScheduleRunnerPlugin::run_loop(Duration::from_secs_f64(1.0 / 60.0)));
    } else {
        app.add_plugins(DefaultPlugins.set(window_plugin));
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
    args: Res<Args>,
    mut stats: ResMut<Stats>,
) {
    let scene: SceneYaml = serde_yaml::from_str(
        &std::fs::read_to_string(&args.scene).unwrap_or_else(|e| panic!("{}: {e}", args.scene.display())),
    )
    .expect("parse scene.yaml");

    let world = commands
        .spawn((WorldZUp, Transform::from_rotation(Quat::from_rotation_x(-FRAC_PI_2)), Visibility::default()))
        .id();

    // --- table (static scenery; the physics side owns its own table) ---
    let t = &scene.table;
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

    // --- cube: exists in this renderer's scene; drawn only while a packet carries "cube" ---
    let cube = commands
        .spawn((
            Mesh3d(meshes.add(Cuboid::new(1.0, 1.0, 1.0))),
            MeshMaterial3d(materials.add(StandardMaterial {
                base_color: srgba(scene.cube.rgba),
                perceptual_roughness: 0.5,
                ..default()
            })),
            Transform::from_scale(Vec3::splat(scene.cube.size)),
            Visibility::Hidden,
            SceneObject { name: scene.cube.name.clone(), base_size: scene.cube.size },
        ))
        .id();
    commands.entity(world).add_child(cube);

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

    // --- lights ---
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

    // --- camera ---
    let (target, yaw, pitch, dist) = match args.camera.as_str() {
        // yaw 0 looks along world +y from the -y side; yaw ~1 = from the front-right, like 01's camera
        "closeup" => CLOSEUP,
        _ => (zup(Vec3::new(0.13, 0.0, 0.09)), 1.0, 0.5, 0.78),
    };
    commands.insert_resource(Orbit {
        target,
        yaw,
        pitch,
        dist,
        auto: args.auto_orbit,
        home: (target, yaw, pitch, dist),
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
            Text::new("L-drag orbit | R-drag pan | wheel zoom | O auto-orbit | R reset | C close-up | P screenshot | Esc quit"),
            TextFont { font_size: FontSize::Px(13.0), ..default() },
            TextColor(Color::srgba(1.0, 1.0, 1.0, 0.6)),
        ));
    }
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
    while shots.next < shots.requested.len() {
        let (t, path) = shots.requested[shots.next].clone();
        if !(prev < t && now >= t) {
            break;
        }
        info!("screenshot at sim_time {now:.3} -> {}", path.display());
        let saved = shots.saved.clone();
        let shot = match &off {
            Some(o) => Screenshot::image(o.0.clone()),
            None => Screenshot::primary_window(),
        };
        commands
            .spawn(shot)
            .observe(save_to_disk(path))
            .observe(move |_: On<ScreenshotCaptured>| {
                saved.fetch_add(1, Ordering::SeqCst);
            });
        shots.next += 1;
    }
}

fn orbit_camera(
    mut orbit: ResMut<Orbit>,
    buttons: Option<Res<ButtonInput<MouseButton>>>,
    motion: Option<Res<AccumulatedMouseMotion>>,
    scroll: Option<Res<AccumulatedMouseScroll>>,
    time: Res<Time>,
    mut cam: Query<&mut Transform, With<Camera3d>>,
) {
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
    for mut tf in &mut cam {
        tf.translation = orbit.target + rot * Vec3::new(0.0, 0.0, orbit.dist);
        tf.look_at(orbit.target, Vec3::Y);
    }
}

fn keyboard(
    mut commands: Commands,
    keys: Option<Res<ButtonInput<KeyCode>>>,
    mut orbit: ResMut<Orbit>,
    args: Res<Args>,
    mut n: Local<u32>,
    mut exit: MessageWriter<AppExit>,
) {
    let Some(keys) = keys else { return };
    if keys.just_pressed(KeyCode::KeyO) {
        orbit.auto = !orbit.auto;
    }
    if keys.just_pressed(KeyCode::KeyR) {
        (orbit.target, orbit.yaw, orbit.pitch, orbit.dist) = orbit.home;
    }
    if keys.just_pressed(KeyCode::KeyC) {
        (orbit.target, orbit.yaw, orbit.pitch, orbit.dist) = CLOSEUP;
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
    time: Res<Time>,
    mut fps: Local<f32>,
    mut text: Query<&mut Text, With<Overlay>>,
) {
    let dt = time.delta_secs().max(1e-4);
    *fps = if *fps == 0.0 { 1.0 / dt } else { *fps * 0.95 + 0.05 / dt };
    let Ok(mut text) = text.single_mut() else { return };
    let header = "RENDERER  Bevy 0.20.1 (wgpu) - zero physics\n";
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
