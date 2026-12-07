use super::types::{Quatf, Vector3f};

/// 从 `src` 转到 `dst` 的最短旋转。反向平行时，取与源向量最不平行的坐标轴叉乘得到旋转轴。
pub(super) fn shortest_arc_quat(src: Vector3f, dst: Vector3f) -> Quatf {
    let mut cr = src.cross(&dst);
    let dt = src.dot(&dst);

    let w = if cr.norm() < 1e-5 && dt < 0.0 {
        // 180° 反向：取 |src| 最小分量对应的坐标轴
        let abs = src.abs();
        let axis = if abs[0] < abs[1] {
            if abs[0] < abs[2] {
                Vector3f::x()
            } else {
                Vector3f::z()
            }
        } else if abs[1] < abs[2] {
            Vector3f::y()
        } else {
            Vector3f::z()
        };

        cr = src.cross(&axis);
        0.0
    } else {
        // 常规情况：半程四元数解
        dt + (src.norm_squared() * dst.norm_squared()).sqrt()
    };

    Quatf::from_quaternion(nalgebra::Quaternion::new(w, cr[0], cr[1], cr[2]))
}
