//! Strict static NDJSON input/output contracts and runtime validation.

use serde::de::DeserializeOwned;
use serde::{Deserialize, Serialize};
use serde_json::Value;

pub const MAX_LINE_BYTES: usize = 64 * 1024;
pub const MAX_DEBUG_BYTES: usize = 8 * 1024;

fn finite(v: f64, name: &str) -> Result<(), String> {
    if v.is_finite() {
        Ok(())
    } else {
        Err(format!("{name} must be finite"))
    }
}

fn vec3(v: [f64; 3], name: &str) -> Result<(), String> {
    for (i, x) in v.iter().enumerate() {
        finite(*x, &format!("{name}[{i}]"))?;
    }
    Ok(())
}

// ---------------------------------------------------------------------------
// Inputs (serialized by the simulator)
// ---------------------------------------------------------------------------

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct NavInput {
    pub gps_pos: [f64; 3],
    pub imu_accel: [f64; 3],
    pub imu_gyro: [f64; 3],
    pub gps_valid: bool,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct GuidanceInput {
    pub pos: [f64; 3],
    pub vel: [f64; 3],
    pub target_pos: [f64; 3],
    pub target_vel: [f64; 3],
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct AutopilotInput {
    pub desired_pitch: f64,
    pub desired_yaw: f64,
    pub attitude: [f64; 3],
    pub angular_vel: [f64; 3],
    pub mach: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct PropulsionInput {
    pub mach: f64,
    pub altitude: f64,
    pub booster_fuel: f64,
    pub ramjet_fuel: f64,
    pub air_density: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct RadarReturn {
    pub id: u32,
    pub pos: [f64; 3],
    pub vel: [f64; 3],
    pub rcs: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct SeekerInput {
    pub returns: Vec<RadarReturn>,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct AltimeterInput {
    pub radar_altitude: f64,
    pub terrain_slope: f64,
    pub range_to_target: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct AirDataInput {
    pub dynamic_pressure: f64,
    pub skin_temp_c: f64,
}

// ---------------------------------------------------------------------------
// Outputs (validated from modules)
// ---------------------------------------------------------------------------

pub trait ValidateRange {
    fn validate_range(&self) -> Result<(), String>;
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ClockOutput {
    pub tick: u64,
    pub sim_time_s: f64,
}

impl ValidateRange for ClockOutput {
    fn validate_range(&self) -> Result<(), String> {
        finite(self.sim_time_s, "sim_time_s")
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct NavOutput {
    pub pos: [f64; 3],
    pub vel: [f64; 3],
    pub attitude: [f64; 3],
}

impl ValidateRange for NavOutput {
    fn validate_range(&self) -> Result<(), String> {
        vec3(self.pos, "pos")?;
        vec3(self.vel, "vel")?;
        vec3(self.attitude, "attitude")
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GuidanceOutput {
    pub desired_pitch: f64,
    pub desired_yaw: f64,
}

impl ValidateRange for GuidanceOutput {
    fn validate_range(&self) -> Result<(), String> {
        finite(self.desired_pitch, "desired_pitch")?;
        finite(self.desired_yaw, "desired_yaw")?;
        if !(-1.5..=1.5).contains(&self.desired_pitch) {
            return Err(format!(
                "desired_pitch {} rad out of range [-1.5, 1.5]",
                self.desired_pitch
            ));
        }
        if !(-1.5..=1.5).contains(&self.desired_yaw) {
            return Err(format!(
                "desired_yaw {} rad out of range [-1.5, 1.5]",
                self.desired_yaw
            ));
        }
        Ok(())
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AutopilotOutput {
    pub fin_pitch: f64,
    pub fin_yaw: f64,
    pub fin_roll: f64,
}

impl ValidateRange for AutopilotOutput {
    fn validate_range(&self) -> Result<(), String> {
        for (v, name) in [
            (self.fin_pitch, "fin_pitch"),
            (self.fin_yaw, "fin_yaw"),
            (self.fin_roll, "fin_roll"),
        ] {
            finite(v, name)?;
            if !(-1.0..=1.0).contains(&v) {
                return Err(format!("{name} {v} out of range [-1.0, 1.0]"));
            }
        }
        Ok(())
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PropulsionOutput {
    pub jettison_booster: bool,
    pub ignite_ramjet: bool,
    pub throttle: f64,
}

impl ValidateRange for PropulsionOutput {
    fn validate_range(&self) -> Result<(), String> {
        finite(self.throttle, "throttle")?;
        if !(0.0..=1.0).contains(&self.throttle) {
            return Err(format!(
                "throttle {} out of range [0.0, 1.0]",
                self.throttle
            ));
        }
        Ok(())
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SeekerOutput {
    pub target_pos: [f64; 3],
    pub target_vel: [f64; 3],
}

impl ValidateRange for SeekerOutput {
    fn validate_range(&self) -> Result<(), String> {
        vec3(self.target_pos, "target_pos")?;
        vec3(self.target_vel, "target_vel")
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AltimeterOutput {
    pub altitude_bias_cmd: f64,
}

impl ValidateRange for AltimeterOutput {
    fn validate_range(&self) -> Result<(), String> {
        finite(self.altitude_bias_cmd, "altitude_bias_cmd")?;
        if !(-0.6..=0.6).contains(&self.altitude_bias_cmd) {
            return Err(format!(
                "altitude_bias_cmd {} rad out of range [-0.6, 0.6]",
                self.altitude_bias_cmd
            ));
        }
        Ok(())
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AirDataOutput {
    pub max_g_limit: f64,
    pub max_throttle_cap: f64,
}

impl ValidateRange for AirDataOutput {
    fn validate_range(&self) -> Result<(), String> {
        finite(self.max_g_limit, "max_g_limit")?;
        finite(self.max_throttle_cap, "max_throttle_cap")?;
        if !(1.0..=60.0).contains(&self.max_g_limit) {
            return Err(format!(
                "max_g_limit {} out of range [1, 60]",
                self.max_g_limit
            ));
        }
        if !(0.0..=1.0).contains(&self.max_throttle_cap) {
            return Err(format!(
                "max_throttle_cap {} out of range [0.0, 1.0]",
                self.max_throttle_cap
            ));
        }
        Ok(())
    }
}

/// Parse and strictly validate one NDJSON response line. Returns the typed
/// output and the optional `debug` object.
pub fn parse_output<T: DeserializeOwned + ValidateRange>(
    text: &str,
) -> Result<(T, Option<Value>), String> {
    if text.len() > MAX_LINE_BYTES {
        return Err(format!("line exceeds {MAX_LINE_BYTES} bytes"));
    }
    let mut value: Value =
        serde_json::from_str(text.trim()).map_err(|e| format!("invalid JSON: {e}"))?;
    let object = value
        .as_object_mut()
        .ok_or_else(|| "output must be a JSON object".to_string())?;
    let debug = object.remove("debug");
    if let Some(debug_value) = &debug {
        if !debug_value.is_object() {
            return Err("debug must be a JSON object".to_string());
        }
        let size = serde_json::to_string(debug_value)
            .map(|s| s.len())
            .unwrap_or(usize::MAX);
        if size > MAX_DEBUG_BYTES {
            return Err(format!("debug object exceeds {MAX_DEBUG_BYTES} bytes"));
        }
    }
    let parsed: T =
        serde_json::from_value(value).map_err(|e| format!("contract violation: {e}"))?;
    parsed
        .validate_range()
        .map_err(|e| format!("contract violation: {e}"))?;
    Ok((parsed, debug))
}

/// Serialize an input struct as one compact JSON line (no trailing newline).
pub fn encode_input<T: Serialize>(input: &T) -> Result<String, String> {
    let text = serde_json::to_string(input).map_err(|e| format!("encode input: {e}"))?;
    if text.contains('\n') || text.contains('\r') {
        return Err("encoded input contains newline".to_string());
    }
    Ok(text)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn debug_field_is_extracted_and_ignored_by_physics() {
        let (out, debug) = parse_output::<AutopilotOutput>(
            r#"{"fin_pitch":0.1,"fin_yaw":-0.2,"fin_roll":0.0,"debug":{"err":0.4,"note":"ok"}}"#,
        )
        .unwrap();
        assert_eq!(out.fin_pitch, 0.1);
        let debug = debug.unwrap();
        assert_eq!(debug["err"], 0.4);
    }

    #[test]
    fn unknown_fields_are_rejected() {
        let err = parse_output::<AutopilotOutput>(
            r#"{"fin_pitch":0.1,"fin_yaw":-0.2,"fin_roll":0.0,"extra":1}"#,
        )
        .unwrap_err();
        assert!(err.contains("contract violation"), "{err}");
    }

    #[test]
    fn missing_wrong_type_and_non_object_are_rejected() {
        assert!(parse_output::<AutopilotOutput>(r#"{"fin_pitch":0.1}"#).is_err());
        assert!(parse_output::<AutopilotOutput>(
            r#"{"fin_pitch":"0.1","fin_yaw":-0.2,"fin_roll":0.0}"#
        )
        .is_err());
        assert!(parse_output::<AutopilotOutput>("[1,2,3]").is_err());
        assert!(parse_output::<AutopilotOutput>("not json").is_err());
    }

    #[test]
    fn out_of_range_control_surfaces_are_rejected() {
        let err =
            parse_output::<AutopilotOutput>(r#"{"fin_pitch":1.5,"fin_yaw":0.0,"fin_roll":0.0}"#)
                .unwrap_err();
        assert!(err.contains("out of range"), "{err}");
        assert!(parse_output::<PropulsionOutput>(
            r#"{"jettison_booster":false,"ignite_ramjet":false,"throttle":1.1}"#
        )
        .is_err());
        assert!(
            parse_output::<AirDataOutput>(r#"{"max_g_limit":22.0,"max_throttle_cap":-0.1}"#)
                .is_err()
        );
    }

    #[test]
    fn nan_and_infinity_are_rejected() {
        assert!(
            parse_output::<GuidanceOutput>(r#"{"desired_pitch":NaN,"desired_yaw":0.0}"#).is_err()
        );
        assert!(
            parse_output::<GuidanceOutput>(r#"{"desired_pitch":1e400,"desired_yaw":0.0}"#).is_err()
        );
        assert!(
            parse_output::<GuidanceOutput>(r#"{"desired_pitch":0.1,"desired_yaw":Infinity}"#)
                .is_err()
        );
    }

    #[test]
    fn debug_must_be_object_and_bounded() {
        assert!(parse_output::<GuidanceOutput>(
            r#"{"desired_pitch":0.1,"desired_yaw":0.0,"debug":[1,2]}"#
        )
        .is_err());
        let big = "x".repeat(MAX_DEBUG_BYTES + 10);
        let line =
            format!(r#"{{"desired_pitch":0.1,"desired_yaw":0.0,"debug":{{"big":"{big}"}}}}"#);
        assert!(parse_output::<GuidanceOutput>(&line).is_err());
    }

    #[test]
    fn inputs_encode_as_single_line() {
        let input = GuidanceInput {
            pos: [0.0, 0.0, 10.0],
            vel: [1.0, 2.0, 3.0],
            target_pos: [100.0, 200.0, 0.0],
            target_vel: [0.0, 0.0, 0.0],
        };
        let line = encode_input(&input).unwrap();
        assert!(!line.contains('\n'));
        let back: GuidanceInput = serde_json::from_str(&line).unwrap();
        assert_eq!(back, input);
    }
}
