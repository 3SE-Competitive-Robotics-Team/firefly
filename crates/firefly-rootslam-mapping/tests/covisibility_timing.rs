//! 协视权重重建的耗时测量；`covisibility` 在地图维护时全量重算。

use firefly_camera_models::calibration::Calibration;
use firefly_camera_models::camera::generic_camera::GenericCamera;
use firefly_camera_models::camera::pinhole_camera::PinholeCamera;
use firefly_rootslam_mapping::map::{
    KeyframeId, MapLandmark, MapObservation, MapPolicy, MapSnapshot, ObservationKey, PersistentMap,
};
use nalgebra::{Isometry3, Vector2, Vector3, Vector4};
use std::collections::BTreeMap;
use std::time::Instant;

fn calibration() -> Calibration<f64> {
    let camera = GenericCamera::Pinhole(PinholeCamera::new(Vector4::new(300., 300., 320., 240.)));
    Calibration {
        intrinsics: vec![camera.clone(), camera],
        t_i_c: vec![Isometry3::identity(), Isometry3::translation(0.2, 0., 0.)],
        ..Calibration::default()
    }
}

/// 每个地标被连续 `WINDOW` 个关键帧观测，接近真实的双目短跟踪窗口。
const KEYFRAMES: i64 = 400;
const LANDMARKS: u64 = 6_000;
const WINDOW: i64 = 6;

fn snapshot() -> MapSnapshot {
    let mut map = MapSnapshot::default();
    for id in 0..KEYFRAMES {
        map.keyframes.insert(
            id,
            firefly_rootslam_mapping::map::MapKeyframe {
                id,
                t_w_b: Isometry3::identity(),
                active: true,
                features: Vec::new(),
                images: None,
            },
        );
    }
    for id in 0..LANDMARKS {
        let host: KeyframeId = (id as i64 * 7) % (KEYFRAMES - WINDOW);
        let mut observations = BTreeMap::new();
        for k in 0..WINDOW {
            observations.insert(
                ObservationKey {
                    keyframe: host + k,
                    camera: (id as usize + k as usize) % 2,
                    feature: id as usize,
                },
                MapObservation {
                    pixel: Vector2::new(160., 120.),
                },
            );
        }
        map.landmarks.insert(
            id,
            MapLandmark {
                id,
                host,
                position: Vector3::new(0., 0., 3.),
                observations,
            },
        );
    }
    map
}

#[test]
#[ignore = "Release timing of the covisibility rebuild"]
fn covisibility_timing() {
    let mut map = PersistentMap::new(calibration(), MapPolicy::paper_thresholds()).unwrap();
    map.snapshot = snapshot();
    let mut samples = Vec::new();
    for _ in 0..24 {
        let started = Instant::now();
        let weights = std::hint::black_box(map.covisibility());
        samples.push(started.elapsed().as_secs_f64() * 1e6);
        assert!(weights.iter().all(|(_, count)| *count > 0));
    }
    samples.sort_by(f64::total_cmp);
    println!(
        "covisibility_us p50={:.1} p95={:.1} ({} 地标 × 窗口 {})",
        samples[12], samples[22], LANDMARKS, WINDOW
    );
}
