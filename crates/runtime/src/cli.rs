//! Zero-dependency CLI argument parser for the `rustrbo` binary.

use std::path::PathBuf;

use crate::RuntimeError;

/// Parsed CLI options for `rustrbo`.
#[derive(Clone, Debug, PartialEq)]
pub struct CliArgs {
    pub config_path: PathBuf,
    pub sim_steps: u64,
    pub record_path: Option<PathBuf>,
    pub replay_path: Option<PathBuf>,
    pub serve_telemetry: bool,
    pub help: bool,
}

impl Default for CliArgs {
    fn default() -> Self {
        Self {
            config_path: PathBuf::from("configs/robot_sim_diffdrive.toml"),
            sim_steps: 100,
            record_path: None,
            replay_path: None,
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
    --record <PATH>      Record telemetry and edge cases to an MCAP file
    --replay <PATH>      Replay and summarize an existing MCAP file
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
                let val = iter
                    .next()
                    .ok_or_else(|| RuntimeError::Cli("--sim-steps requires a number".to_string()))?;
                parsed.sim_steps = val.parse::<u64>().map_err(|_| {
                    RuntimeError::Cli(format!("invalid --sim-steps value: '{val}'"))
                })?;
            }
            "--record" => {
                let val = iter
                    .next()
                    .ok_or_else(|| RuntimeError::Cli("--record requires a file path".to_string()))?;
                parsed.record_path = Some(PathBuf::from(val));
            }
            "--replay" => {
                let val = iter
                    .next()
                    .ok_or_else(|| RuntimeError::Cli("--replay requires a file path".to_string()))?;
                parsed.replay_path = Some(PathBuf::from(val));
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
            "--record",
            "out.mcap",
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
        assert_eq!(parsed.record_path, Some(PathBuf::from("out.mcap")));
        assert!(parsed.serve_telemetry);
    }

    #[test]
    fn rejects_unknown_and_missing_value() {
        assert!(parse_args(vec!["--bogus".to_string()]).is_err());
        assert!(parse_args(vec!["--sim-steps".to_string()]).is_err());
        assert!(parse_args(vec!["--sim-steps".to_string(), "abc".to_string()]).is_err());
    }
}
