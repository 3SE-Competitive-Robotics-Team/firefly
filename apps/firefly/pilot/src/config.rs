use firefly_flight::{ControlParams, FsmParams};
use serde::Deserialize;

#[derive(Deserialize, Clone, Debug)]
#[serde(deny_unknown_fields)]
pub struct PilotConfig {
    #[serde(default)]
    pub device: std::path::PathBuf,
    /// 控制环频率（Hz）。指令按此频率发布，被控对象取最新样本。
    #[serde(default = "d_rate_hz")]
    pub rate_hz: f64,
    /// 多旋翼控制核心参数（角速度/姿态/位置环、分配 airmode）。
    #[serde(default)]
    pub control: ControlParams,
    /// 飞行状态机参数（起降高度/速率、参考失联超时、落地判据）。
    #[serde(default)]
    pub fsm: FsmParams,
}

fn d_rate_hz() -> f64 {
    50.0
}

impl PilotConfig {
    pub fn validate(&self) -> firefly_error::Result<()> {
        if !self.rate_hz.is_finite() || self.rate_hz <= 0. {
            return Err(firefly_error::Error::new(
                firefly_error::ErrorKind::InvalidArgument,
                "rate_hz must be finite and positive",
            ));
        }
        self.fsm.validate()?;
        self.control.validate()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn shipped_config_is_valid() {
        let config: PilotConfig =
            toml::from_str(include_str!("../../../../configs/pilot.toml")).unwrap();
        config.validate().unwrap();
    }

    #[test]
    fn rejects_unknown_fields_and_invalid_control_values() {
        for source in [
            "rate_hzz = 1000",
            "[control]\npositon = {}",
            "[control.rate]\npp = [1, 1, 1]",
            "[control.attitude]\nyaw_weigth = 0.4",
            "[control.position]\nvel_pp = [1, 1, 1]",
            "[control.allocation]\nairmod = 1",
            "[fsm]\nreference_timout = 1",
        ] {
            assert!(toml::from_str::<PilotConfig>(source).is_err(), "{source}");
        }
        for source in [
            "[control.allocation]\nairmode = 255",
            "[control.rate]\np = [nan, 1, 1]",
            "[control.attitude]\nyaw_weight = 2",
        ] {
            assert!(
                toml::from_str::<PilotConfig>(source)
                    .unwrap()
                    .validate()
                    .is_err(),
                "{source}"
            );
        }
        let zero_limits: PilotConfig = toml::from_str(
            "[control.rate]\nmax_deg_s = [0, 0, 0]\n[control.position]\nvel_max_horizontal = 0\nvel_max_up = 0\nvel_max_down = 0\n[control.attitude]\nref_model_freq = 0",
        ).unwrap();
        zero_limits.validate().unwrap();
    }

    #[test]
    fn rejects_landing_limits_that_cannot_confirm_contact() {
        for name in [
            "land_descent_rate",
            "land_accel",
            "land_jerk",
            "on_ground_velocity",
            "land_complete_hold",
        ] {
            for value in ["0", "-0.1", "nan", "inf"] {
                let config: PilotConfig =
                    toml::from_str(&format!("[fsm]\n{name} = {value}")).unwrap();
                assert!(config.validate().is_err(), "{name}={value}");
            }
        }
        for value in ["-0.1", "nan", "inf"] {
            let config: PilotConfig =
                toml::from_str(&format!("[fsm]\non_ground_altitude = {value}")).unwrap();
            assert!(config.validate().is_err());
        }
    }
}
