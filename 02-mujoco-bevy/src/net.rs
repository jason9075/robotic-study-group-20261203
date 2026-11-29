//! link-pose-v1 receiver (see common/SPEC.md). Non-blocking UDP, drained every frame; only the
//! newest packet is applied. This is the ONLY input that moves anything in the scene.

use bevy::prelude::*;
use serde::Deserialize;
use std::collections::{HashMap, VecDeque};
use std::net::UdpSocket;
use std::time::{Duration, Instant};

#[derive(Deserialize, Clone, Copy, Debug)]
pub struct Pose {
    pub p: [f64; 3],
    pub q: [f64; 4], // [w, x, y, z]
}

impl Pose {
    /// Pose in the Z-up world frame as a Bevy Transform (no axis change here: the scene root does it).
    pub fn transform(&self) -> Transform {
        let [w, x, y, z] = self.q;
        let q = Quat::from_xyzw(x as f32, y as f32, z as f32, w as f32).normalize();
        Transform::from_xyz(self.p[0] as f32, self.p[1] as f32, self.p[2] as f32).with_rotation(q)
    }
}

#[derive(Deserialize, Clone, Debug)]
pub struct Object {
    pub p: [f64; 3],
    pub q: [f64; 4],
    #[serde(default)]
    pub size: Option<[f64; 3]>,
}

impl Object {
    pub fn pose(&self) -> Pose {
        Pose { p: self.p, q: self.q }
    }
}

/// Unknown keys are ignored silently (serde default behaviour), as the SPEC requires.
#[derive(Deserialize, Clone, Debug)]
pub struct Packet {
    pub schema: String,
    #[serde(default)]
    pub source: String,
    #[serde(default)]
    pub seq: u64,
    #[serde(default)]
    pub sim_time: f64,
    #[serde(default)]
    pub links: HashMap<String, Pose>,
    #[serde(default)]
    pub objects: HashMap<String, Object>,
}

#[derive(Resource)]
pub struct Receiver {
    sock: UdpSocket,
    pub addr: String,
    arrivals: VecDeque<Instant>,
    pub latest: Option<Packet>,
    /// set when a new packet was received this frame (consumed by the apply system)
    pub fresh: bool,
    pub last_rx: Option<Instant>,
    pub first_rx: Option<Instant>,
    pub total: u64,
    pub bad: u64,
    pub wrong_schema: u64,
    last_warn: HashMap<&'static str, Instant>,
}

impl Receiver {
    pub fn bind(addr: &str) -> std::io::Result<Self> {
        let sock = UdpSocket::bind(addr)?;
        sock.set_nonblocking(true)?;
        Ok(Self {
            sock,
            addr: addr.to_string(),
            arrivals: VecDeque::new(),
            latest: None,
            fresh: false,
            last_rx: None,
            first_rx: None,
            total: 0,
            bad: 0,
            wrong_schema: 0,
            last_warn: HashMap::new(),
        })
    }

    /// Packets per second over the last second of wall time.
    pub fn rate(&self) -> f32 {
        self.arrivals.len() as f32
    }

    pub fn age(&self) -> Option<Duration> {
        self.last_rx.map(|t| t.elapsed())
    }

    fn warn(&mut self, kind: &'static str, msg: String) {
        // Loud, but throttled to once per second per kind so a misconfigured sender cannot flood the log.
        if self.last_warn.get(kind).is_none_or(|t| t.elapsed() > Duration::from_secs(1)) {
            warn!("{msg}");
            self.last_warn.insert(kind, Instant::now());
        }
    }

    /// Drain the socket; keep only the newest valid packet.
    pub fn poll(&mut self) {
        let mut buf = [0u8; 65536];
        let mut newest: Option<Vec<u8>> = None;
        loop {
            match self.sock.recv_from(&mut buf) {
                Ok((n, _)) => {
                    let now = Instant::now();
                    self.arrivals.push_back(now);
                    self.total += 1;
                    self.last_rx = Some(now);
                    self.first_rx.get_or_insert(now);
                    newest = Some(buf[..n].to_vec());
                }
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => break,
                Err(e) => {
                    self.warn("recv", format!("udp recv error: {e}"));
                    break;
                }
            }
        }
        let cutoff = Instant::now() - Duration::from_secs(1);
        while self.arrivals.front().is_some_and(|t| *t < cutoff) {
            self.arrivals.pop_front();
        }
        let Some(bytes) = newest else { return };
        match serde_json::from_slice::<Packet>(&bytes) {
            Ok(p) if p.schema == "link-pose-v1" => {
                self.latest = Some(p);
                self.fresh = true;
            }
            Ok(p) => {
                self.wrong_schema += 1;
                self.warn("schema", format!("ignoring packet with unknown schema {:?} (expected link-pose-v1)", p.schema));
            }
            Err(e) => {
                self.bad += 1;
                self.warn("malformed", format!("ignoring malformed packet: {e}"));
            }
        }
    }
}
