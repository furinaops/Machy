//! Child-process spawning, interpreter resolution, build hooks, and
//! line-delimited JSON pipe IPC with strict watchdog timeouts.

use std::collections::VecDeque;
use std::ffi::OsString;
use std::fs;
use std::io::{BufRead, BufReader, Write};
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdin, ChildStdout, Command, Stdio};
use std::sync::mpsc::{self, Receiver, RecvTimeoutError, Sender};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::Duration;

use crate::bus::schemas::MAX_LINE_BYTES;
use crate::model::Slot;

#[derive(Clone, Debug)]
pub struct ModuleCommand {
    pub program: OsString,
    pub args: Vec<OsString>,
    pub description: String,
}

#[derive(Clone, Debug)]
pub struct BuildFailure {
    pub command: String,
    pub status: String,
    pub stderr: String,
}

impl BuildFailure {
    pub fn message(&self) -> String {
        let mut text = format!("build failed ({}): {}", self.status, self.command);
        if !self.stderr.trim().is_empty() {
            text.push_str(" | ");
            text.push_str(self.stderr.trim());
        }
        text
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum RequestError {
    Timeout,
    ContractViolation(String),
    Crashed(String),
}

impl RequestError {
    pub fn message(&self) -> String {
        match self {
            RequestError::Timeout => "watchdog timeout".to_string(),
            RequestError::ContractViolation(msg) | RequestError::Crashed(msg) => msg.clone(),
        }
    }
}

/// Expand a leading `~` and resolve relative paths against `base_dir`
/// without checking that the target exists yet.
pub fn expand_module_path(raw: &str, base_dir: &Path) -> Result<PathBuf, String> {
    let trimmed = raw.trim();
    if trimmed.is_empty() {
        return Err("empty module path".to_string());
    }
    let expanded = if trimmed == "~" {
        home_dir()?
    } else if let Some(rest) = trimmed.strip_prefix("~/") {
        home_dir()?.join(rest)
    } else {
        PathBuf::from(trimmed)
    };
    if expanded.is_absolute() {
        Ok(expanded)
    } else {
        Ok(base_dir.join(expanded))
    }
}

/// Expand a leading `~`, resolve relative paths against `base_dir`, and
/// verify the target is an existing file.
pub fn resolve_module_path(raw: &str, base_dir: &Path) -> Result<PathBuf, String> {
    let path = expand_module_path(raw, base_dir)?;
    let meta = fs::metadata(&path).map_err(|e| format!("{}: {e}", path.display()))?;
    if !meta.is_file() {
        return Err(format!("{} is not a file", path.display()));
    }
    let path = fs::canonicalize(&path).unwrap_or(path);
    Ok(path)
}

fn home_dir() -> Result<PathBuf, String> {
    std::env::var_os("HOME")
        .or_else(|| std::env::var_os("USERPROFILE"))
        .map(PathBuf::from)
        .ok_or_else(|| "cannot expand '~': HOME is not set".to_string())
}

fn is_executable(path: &Path) -> bool {
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        fs::metadata(path)
            .map(|m| m.permissions().mode() & 0o111 != 0)
            .unwrap_or(false)
    }
    #[cfg(not(unix))]
    {
        path.extension()
            .and_then(|e| e.to_str())
            .map(|e| {
                e.eq_ignore_ascii_case("exe")
                    || e.eq_ignore_ascii_case("bat")
                    || e.eq_ignore_ascii_case("cmd")
            })
            .unwrap_or(false)
    }
}

/// Decide how to launch a configured module path according to its extension
/// and executable bit.
pub fn resolve_command(path: &Path) -> Result<ModuleCommand, String> {
    let display = path.display().to_string();
    let ext = path
        .extension()
        .and_then(|e| e.to_str())
        .map(|e| e.to_ascii_lowercase());
    let path_os = path.as_os_str().to_os_string();
    match ext.as_deref() {
        Some("py") => Ok(ModuleCommand {
            program: OsString::from("python3"),
            args: vec![OsString::from("-u"), path_os],
            description: format!("python3 -u {display}"),
        }),
        Some("js") => Ok(ModuleCommand {
            program: OsString::from("node"),
            args: vec![path_os],
            description: format!("node {display}"),
        }),
        Some("lua") => Ok(ModuleCommand {
            program: OsString::from("lua"),
            args: vec![path_os],
            description: format!("lua {display}"),
        }),
        _ if is_executable(path) || ext.as_deref() == Some("exe") => Ok(ModuleCommand {
            program: path_os,
            args: Vec::new(),
            description: display,
        }),
        _ => Err(format!(
            "{display} is not executable and has no supported interpreter extension (.py, .js, .lua)"
        )),
    }
}

/// Run an optional build hook. `build_cmd` from the loadout overrides the
/// implicit `<path>.build` script.
pub fn run_build_hook(
    module_path: &Path,
    build_cmd: Option<&str>,
) -> Result<Option<String>, BuildFailure> {
    let working_dir = module_path
        .parent()
        .map(Path::to_path_buf)
        .unwrap_or_else(|| PathBuf::from("."));

    let (command_text, mut command) =
        if let Some(cmd) = build_cmd.map(str::trim).filter(|c| !c.is_empty()) {
            (cmd.to_string(), shell_command(cmd))
        } else {
            let implicit = PathBuf::from(format!("{}.build", module_path.display()));
            if !implicit.exists() {
                return Ok(None);
            }
            if is_executable(&implicit) {
                (implicit.display().to_string(), Command::new(&implicit))
            } else {
                let text = implicit.display().to_string();
                (text.clone(), shell_file_command(&implicit))
            }
        };

    command
        .current_dir(&working_dir)
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());
    let output = command.output().map_err(|e| BuildFailure {
        command: command_text.clone(),
        status: "spawn error".to_string(),
        stderr: e.to_string(),
    })?;
    let stderr = String::from_utf8_lossy(&output.stderr).to_string();
    let stdout = String::from_utf8_lossy(&output.stdout).to_string();
    if !output.status.success() {
        return Err(BuildFailure {
            command: command_text,
            status: output
                .status
                .code()
                .map(|c| format!("exit {c}"))
                .unwrap_or_else(|| "signal".to_string()),
            stderr,
        });
    }
    let mut log = String::new();
    if !stdout.trim().is_empty() {
        log.push_str(stdout.trim());
    }
    if !stderr.trim().is_empty() {
        if !log.is_empty() {
            log.push('\n');
        }
        log.push_str(stderr.trim());
    }
    Ok(if log.is_empty() { None } else { Some(log) })
}

#[cfg(unix)]
fn shell_command(cmd: &str) -> Command {
    let mut c = Command::new("sh");
    c.arg("-c").arg(cmd);
    c
}

#[cfg(not(unix))]
fn shell_command(cmd: &str) -> Command {
    let mut c = Command::new("cmd");
    c.arg("/C").arg(cmd);
    c
}

#[cfg(unix)]
fn shell_file_command(path: &Path) -> Command {
    let mut c = Command::new("sh");
    c.arg(path);
    c
}

#[cfg(not(unix))]
fn shell_file_command(path: &Path) -> Command {
    shell_command(&path.display().to_string())
}

fn read_line_bounded(reader: &mut BufReader<ChildStdout>) -> Result<String, String> {
    let mut buf: Vec<u8> = Vec::new();
    loop {
        let available = reader
            .fill_buf()
            .map_err(|e| format!("stdout read error: {e}"))?;
        if available.is_empty() {
            if buf.is_empty() {
                return Err("process closed stdout".to_string());
            }
            break;
        }
        if let Some(pos) = available.iter().position(|b| *b == b'\n') {
            buf.extend_from_slice(&available[..=pos]);
            reader.consume(pos + 1);
            break;
        }
        let len = available.len();
        buf.extend_from_slice(available);
        reader.consume(len);
        if buf.len() > MAX_LINE_BYTES {
            return Err(format!("output line exceeds {MAX_LINE_BYTES} bytes"));
        }
    }
    if buf.len() > MAX_LINE_BYTES {
        return Err(format!("output line exceeds {MAX_LINE_BYTES} bytes"));
    }
    let text =
        String::from_utf8(buf).map_err(|_| "module output is not valid UTF-8".to_string())?;
    Ok(text.trim_end_matches(['\n', '\r']).to_string())
}

const STDERR_TAIL_LINES: usize = 40;

/// A live child-process module with dedicated pipe-reader threads.
pub struct ProcessModule {
    display: String,
    child: Option<Child>,
    request_tx: Option<Sender<Vec<u8>>>,
    response_rx: Receiver<Result<String, String>>,
    stderr_tail: Arc<Mutex<VecDeque<String>>>,
    io_worker: Option<JoinHandle<()>>,
    stderr_worker: Option<JoinHandle<()>>,
}

impl ProcessModule {
    pub fn spawn(
        slot: Slot,
        path: &Path,
        display: String,
        command: &ModuleCommand,
    ) -> Result<Self, String> {
        let mut cmd = Command::new(&command.program);
        cmd.args(&command.args)
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped());
        if let Some(parent) = path.parent() {
            cmd.current_dir(parent);
        }
        let mut child = cmd
            .spawn()
            .map_err(|e| format!("failed to spawn {}: {e}", command.description))?;
        let stdin: ChildStdin = child
            .stdin
            .take()
            .ok_or_else(|| "failed to capture child stdin".to_string())?;
        let stdout: ChildStdout = child
            .stdout
            .take()
            .ok_or_else(|| "failed to capture child stdout".to_string())?;
        let stderr = child
            .stderr
            .take()
            .ok_or_else(|| "failed to capture child stderr".to_string())?;

        let (request_tx, request_rx) = mpsc::channel::<Vec<u8>>();
        let (response_tx, response_rx) = mpsc::channel::<Result<String, String>>();
        let io_worker = thread::Builder::new()
            .name(format!("ipc-{}-io", slot.name()))
            .spawn(move || {
                let mut stdin = stdin;
                let mut stdout = BufReader::new(stdout);
                while let Ok(payload) = request_rx.recv() {
                    if let Err(e) = stdin
                        .write_all(&payload)
                        .and_then(|_| stdin.write_all(b"\n"))
                        .and_then(|_| stdin.flush())
                    {
                        let _ = response_tx.send(Err(format!("stdin write error: {e}")));
                        break;
                    }
                    match read_line_bounded(&mut stdout) {
                        Ok(line) => {
                            if response_tx.send(Ok(line)).is_err() {
                                break;
                            }
                        }
                        Err(e) => {
                            let _ = response_tx.send(Err(e));
                            break;
                        }
                    }
                }
            })
            .map_err(|e| format!("failed to start io worker: {e}"))?;

        let stderr_tail = Arc::new(Mutex::new(VecDeque::new()));
        let stderr_tail_worker = Arc::clone(&stderr_tail);
        let stderr_worker = thread::Builder::new()
            .name(format!("ipc-{}-stderr", slot.name()))
            .spawn(move || {
                let mut reader = BufReader::new(stderr);
                let mut buf = String::new();
                loop {
                    buf.clear();
                    match reader.read_line(&mut buf) {
                        Ok(0) | Err(_) => break,
                        Ok(_) => {
                            let line = buf.trim_end_matches(['\n', '\r']).to_string();
                            if line.is_empty() {
                                continue;
                            }
                            if let Ok(mut tail) = stderr_tail_worker.lock() {
                                while tail.len() >= STDERR_TAIL_LINES {
                                    tail.pop_front();
                                }
                                tail.push_back(line);
                            }
                        }
                    }
                }
            })
            .map_err(|e| format!("failed to start stderr worker: {e}"))?;

        let _ = slot;
        Ok(Self {
            display,
            child: Some(child),
            request_tx: Some(request_tx),
            response_rx,
            stderr_tail,
            io_worker: Some(io_worker),
            stderr_worker: Some(stderr_worker),
        })
    }

    pub fn display(&self) -> &str {
        &self.display
    }

    pub fn stderr_lines(&self) -> Vec<String> {
        self.stderr_tail
            .lock()
            .map(|q| q.iter().cloned().collect())
            .unwrap_or_default()
    }

    fn stderr_suffix(&self) -> String {
        let lines = self.stderr_lines();
        if lines.is_empty() {
            String::new()
        } else {
            format!(" | stderr: {}", lines.join(" / "))
        }
    }

    /// Send one request line and wait at most `timeout` for one response line.
    pub fn request(&mut self, payload: &str, timeout: Duration) -> Result<String, RequestError> {
        if let Some(child) = self.child.as_mut() {
            match child.try_wait() {
                Ok(Some(status)) => {
                    self.terminate();
                    let msg = format!(
                        "process exited unexpectedly ({status}){}",
                        self.stderr_suffix()
                    );
                    return Err(RequestError::Crashed(msg));
                }
                Ok(None) => {}
                Err(e) => {
                    self.terminate();
                    let msg = format!("failed to poll child: {e}");
                    return Err(RequestError::Crashed(msg));
                }
            }
        } else {
            return Err(RequestError::Crashed("module is not running".to_string()));
        }

        let Some(tx) = self.request_tx.as_ref() else {
            return Err(RequestError::Crashed("module stdin closed".to_string()));
        };
        if tx.send(payload.as_bytes().to_vec()).is_err() {
            let msg = format!("module pipe closed{}", self.stderr_suffix());
            self.terminate();
            return Err(RequestError::Crashed(msg));
        }

        match self.response_rx.recv_timeout(timeout) {
            Ok(Ok(line)) => Ok(line),
            Ok(Err(e)) => {
                self.terminate();
                let protocol_error =
                    e.starts_with("output line exceeds") || e.contains("not valid UTF-8");
                let msg = format!("{e}{}", self.stderr_suffix());
                if protocol_error {
                    Err(RequestError::ContractViolation(msg))
                } else {
                    Err(RequestError::Crashed(msg))
                }
            }
            Err(RecvTimeoutError::Timeout) => {
                self.terminate();
                Err(RequestError::Timeout)
            }
            Err(RecvTimeoutError::Disconnected) => {
                self.terminate();
                let msg = format!("module io worker stopped{}", self.stderr_suffix());
                Err(RequestError::Crashed(msg))
            }
        }
    }

    /// Kill the child, reap it, and join reader threads. Idempotent.
    pub fn terminate(&mut self) {
        if let Some(mut child) = self.child.take() {
            let _ = child.kill();
            let _ = child.wait();
        }
        self.request_tx.take();
        if let Some(handle) = self.io_worker.take() {
            let _ = handle.join();
        }
        if let Some(handle) = self.stderr_worker.take() {
            let _ = handle.join();
        }
    }
}

impl Drop for ProcessModule {
    fn drop(&mut self) {
        self.terminate();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn interpreter_resolution_matches_extension_rules() {
        let py = resolve_command(Path::new("/tmp/module.py")).unwrap();
        assert_eq!(py.program, OsString::from("python3"));
        assert_eq!(
            py.args,
            vec![OsString::from("-u"), OsString::from("/tmp/module.py")]
        );

        let js = resolve_command(Path::new("/tmp/module.js")).unwrap();
        assert_eq!(js.program, OsString::from("node"));
        assert_eq!(js.args, vec![OsString::from("/tmp/module.js")]);

        let lua = resolve_command(Path::new("/tmp/module.lua")).unwrap();
        assert_eq!(lua.program, OsString::from("lua"));
        assert_eq!(lua.args, vec![OsString::from("/tmp/module.lua")]);

        let exe = resolve_command(Path::new("/tmp/tool.exe")).unwrap();
        assert_eq!(exe.program, OsString::from("/tmp/tool.exe"));
        assert!(exe.args.is_empty());

        let shell = resolve_command(Path::new("/bin/sh")).unwrap();
        assert_eq!(shell.program, OsString::from("/bin/sh"));
        assert!(shell.args.is_empty());
    }

    #[test]
    fn non_executable_unknown_extension_is_rejected() {
        let err = resolve_command(Path::new("/definitely/not/executable.txt")).unwrap_err();
        assert!(err.contains("not executable"), "{err}");
    }

    #[test]
    fn relative_paths_expand_against_base_and_tilde_uses_home() {
        let expanded = expand_module_path("modules/nav.py", Path::new("/tmp/base")).unwrap();
        assert_eq!(expanded, PathBuf::from("/tmp/base/modules/nav.py"));
        let absolute = expand_module_path("/opt/nav", Path::new("/tmp/base")).unwrap();
        assert_eq!(absolute, PathBuf::from("/opt/nav"));
        if let Ok(home) = home_dir() {
            let tilde = expand_module_path("~/nav.py", Path::new("/tmp/base")).unwrap();
            assert_eq!(tilde, home.join("nav.py"));
        }
    }

    #[test]
    fn resolve_module_path_requires_existing_file() {
        assert!(resolve_module_path("/definitely/missing/module", Path::new("/tmp")).is_err());
        let existing = Path::new("/bin/sh");
        assert_eq!(
            resolve_module_path("/bin/sh", Path::new("/tmp")).unwrap(),
            fs::canonicalize(existing).unwrap()
        );
    }
}
