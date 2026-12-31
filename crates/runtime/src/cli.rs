//! Zero-dependency CLI argument parser for the `rustrbo` binary.

use std::path::PathBuf;

use serde::{Deserialize, Serialize};

use crate::RuntimeError;

/// Built-in SIL simulation scenarios selectable via `--scenario`.
#[derive(Copy, Clone, Debug, Default, Eq, PartialEq, Serialize, Deserialize)]
pub enum ScenarioKind {
    #[default]
    Corridor,
    Stairs,
    DynamicObstacle,
    LidarDropout,
}

/// Parses a CLI scenario name into a [`ScenarioKind`].
pub fn parse_scenario(raw: &str) -> Result<ScenarioKind, RuntimeError> {
    match raw {
        "corridor" => Ok(ScenarioKind::Corridor),
        "stairs" => Ok(ScenarioKind::Stairs),
        "dynamic-obstacle" => Ok(ScenarioKind::DynamicObstacle),
        "lidar-dropout" => Ok(ScenarioKind::LidarDropout),
        other => Err(RuntimeError::Cli(format!(
            "unknown --scenario value: '{other}' (expected corridor|stairs|dynamic-obstacle|lidar-dropout)"
        ))),
    }
}

/// Parsed CLI options for `rustrbo`.
#[derive(Clone, Debug, PartialEq)]
pub struct CliArgs {
    pub config_path: PathBuf,
    pub sim_steps: u64,
    pub scenario: ScenarioKind,
    pub record_path: Option<PathBuf>,
    pub replay_path: Option<PathBuf>,
    pub export_csv: Option<PathBuf>,
    pub serve_telemetry: bool,
    pub help: bool,
}

impl Default for CliArgs {
    fn default() -> Self {
        Self {
            config_path: PathBuf::from("configs/robot_sim_diffdrive.toml"),
            sim_steps: 100,
            scenario: ScenarioKind::Corridor,
            record_path: None,
            replay_path: None,
            export_csv: None,
            serve_telemetry: false,
            help: false,
        }
    }
}

pub const HELP_TEXT: &str = "\
RustRbo — Zero-panic Rust autonomy stack

USAGE:
    rustrbo [OPTIONS]

OPTIONS:
    --config <PATH>      Path to robot TOML config (default: configs/robot_sim_diffdrive.toml)
    --sim-steps <N>      Number of headless SIL ticks to execute (default: 100)
    --scenario <NAME>    SIL scenario: corridor|stairs|dynamic-obstacle|lidar-dropout
    --record <PATH>      Record telemetry and edge cases to an MCAP file
    --replay <PATH>      Replay and summarize an existing MCAP file
    --export-csv <PATH>  Export per-tick telemetry rows to a CSV file
    --telemetry          Start Axum HTTP/WebSocket telemetry dashboard during run
    -h, --help           Show this help text
";

/// Parses command-line arguments (excluding `argv[0]`).
pub fn parse_args(args: impl IntoIterator<Item = String>) -> Result<CliArgs, RuntimeError> {
    let mut parsed = CliArgs::default();
    let mut iter = args.into_iter();

    while let Some(arg) = iter.next() {
        match arg.as_str() {
            "-h" | "--help" => {
                parsed.help = true;
                return Ok(parsed);
            }
            "--config" => {
                let val = iter
                    .next()
                    .ok_or_else(|| RuntimeError::Cli("--config requires a path".to_string()))?;
                parsed.config_path = PathBuf::from(val);
            }
            "--sim-steps" => {
                let val = iter.next().ok_or_else(|| {
                    RuntimeError::Cli("--sim-steps requires a number".to_string())
                })?;
                parsed.sim_steps = val.parse::<u64>().map_err(|_| {
                    RuntimeError::Cli(format!("invalid --sim-steps value: '{val}'"))
                })?;
            }
            "--scenario" => {
                let val = iter.next().ok_or_else(|| {
                    RuntimeError::Cli("--scenario requires a scenario name".to_string())
                })?;
                parsed.scenario = parse_scenario(&val)?;
            }
            "--record" => {
                let val = iter.next().ok_or_else(|| {
                    RuntimeError::Cli("--record requires a file path".to_string())
                })?;
                parsed.record_path = Some(PathBuf::from(val));
            }
            "--replay" => {
                let val = iter.next().ok_or_else(|| {
                    RuntimeError::Cli("--replay requires a file path".to_string())
                })?;
                parsed.replay_path = Some(PathBuf::from(val));
            }
            "--export-csv" => {
                let val = iter.next().ok_or_else(|| {
                    RuntimeError::Cli("--export-csv requires a file path".to_string())
                })?;
                parsed.export_csv = Some(PathBuf::from(val));
            }
            "--telemetry" => {
                parsed.serve_telemetry = true;
            }
            other => {
                return Err(RuntimeError::Cli(format!("unknown argument: '{other}'")));
            }
        }
    }

    Ok(parsed)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_full_cli_flags() {
        let args = vec![
            "--config",
            "configs/robot_sim_quadruped.toml",
            "--sim-steps",
            "250",
            "--scenario",
            "dynamic-obstacle",
            "--record",
            "out.mcap",
            "--export-csv",
            "run.csv",
            "--telemetry",
        ]
        .into_iter()
        .map(String::from);
        let parsed = parse_args(args).expect("parse");
        assert_eq!(
            parsed.config_path,
            PathBuf::from("configs/robot_sim_quadruped.toml")
        );
        assert_eq!(parsed.sim_steps, 250);
        assert_eq!(parsed.scenario, ScenarioKind::DynamicObstacle);
        assert_eq!(parsed.record_path, Some(PathBuf::from("out.mcap")));
        assert_eq!(parsed.export_csv, Some(PathBuf::from("run.csv")));
        assert!(parsed.serve_telemetry);
    }

    #[test]
    fn parses_all_scenarios_and_rejects_invalid() {
        assert_eq!(
            parse_scenario("corridor").expect("corridor"),
            ScenarioKind::Corridor
        );
        assert_eq!(
            parse_scenario("stairs").expect("stairs"),
            ScenarioKind::Stairs
        );
        assert_eq!(
            parse_scenario("dynamic-obstacle").expect("dyn"),
            ScenarioKind::DynamicObstacle
        );
        assert_eq!(
            parse_scenario("lidar-dropout").expect("drop"),
            ScenarioKind::LidarDropout
        );
        assert!(parse_args(vec!["--scenario".to_string(), "invalid".to_string()]).is_err());
        assert!(parse_args(vec!["--scenario".to_string()]).is_err());
        assert!(parse_args(vec!["--export-csv".to_string()]).is_err());
        assert!(parse_args(vec!["--bogus".to_string()]).is_err());
        assert!(parse_args(vec!["--sim-steps".to_string()]).is_err());
        assert!(parse_args(vec!["--sim-steps".to_string(), "abc".to_string()]).is_err());
    }
}
