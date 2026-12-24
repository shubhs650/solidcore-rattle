// SPDX-License-Identifier: Apache-2.0
//! The types for Rattle.

use std::ffi::OsStr;
use std::fmt::{Display, Formatter};
use std::io::{BufRead, Error, ErrorKind, Read, Result, Write};

/// A program to run: its arguments and the variables it gets besides this process's own.
pub struct Command {
    program: String,
    arguments: Vec<String>,
    variables: Vec<String>,
}

/// How a process ended: its exit code, or the negative number of the signal that ended it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ExitStatus {
    code: i32,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Output {
    pub status: ExitStatus,
    pub stdout: Vec<u8>,
    pub stderr: Vec<u8>,
}

/// What a process's input or output is connected to.
pub struct Stdio;

/// A running process. There is never one.
pub struct Child {
    pub stdin: Option<ChildStdin>,
    pub stdout: Option<ChildStdout>,
    pub stderr: Option<ChildStderr>,
}

pub struct ChildStdin;
pub struct ChildStdout;
pub struct ChildStderr;

/// The raw status of a process, as Linux gives it.
pub trait ExitStatusExt: Sized {
    fn from_raw(raw: i32) -> Self;
    fn signal(&self) -> Option<i32>;
}

fn not_ported() -> Error {
    Error::new(ErrorKind::Unsupported, "not ported: Rattle can't start a process")
}

impl ExitStatus {
    pub fn success(&self) -> bool {
        self.code == 0
    }

    pub fn code(&self) -> Option<i32> {
        (self.code >= 0).then_some(self.code)
    }
}

impl ExitStatusExt for ExitStatus {
    fn from_raw(raw: i32) -> ExitStatus {
        let signal = raw & 0x7f;
        ExitStatus { code: if signal == 0 { (raw >> 8) & 0xff } else { -signal } }
    }

    fn signal(&self) -> Option<i32> {
        (self.code < 0).then_some(-self.code)
    }
}

impl Display for ExitStatus {
    fn fmt(&self, f: &mut Formatter<'_>) -> std::fmt::Result {
        if self.code < 0 { write!(f, "signal: {}", -self.code) } else { write!(f, "exit status: {}", self.code) }
    }
}

impl Stdio {
    pub fn null() -> Stdio {
        Stdio
    }

    pub fn piped() -> Stdio {
        Stdio
    }
}

impl From<std::fs::File> for Stdio {
    fn from(_: std::fs::File) -> Stdio {
        Stdio
    }
}

impl Child {
    pub fn id(&self) -> u32 {
        0
    }

    pub fn kill(&mut self) -> Result<()> {
        Err(not_ported())
    }

    pub fn wait(&mut self) -> Result<ExitStatus> {
        Err(not_ported())
    }

    pub fn try_wait(&mut self) -> Result<Option<ExitStatus>> {
        Err(not_ported())
    }
}

impl Write for ChildStdin {
    fn write(&mut self, _: &[u8]) -> Result<usize> {
        Err(not_ported())
    }

    fn flush(&mut self) -> Result<()> {
        Err(not_ported())
    }
}

impl Read for ChildStdout {
    fn read(&mut self, _: &mut [u8]) -> Result<usize> {
        Err(not_ported())
    }
}

impl Read for ChildStderr {
    fn read(&mut self, _: &mut [u8]) -> Result<usize> {
        Err(not_ported())
    }
}

impl Command {
    pub fn new<P: AsRef<OsStr>>(program: P) -> Command {
        let program = program.as_ref().to_string_lossy().into_owned();
        Command { program, arguments: Vec::new(), variables: Vec::new() }
    }

    pub fn arg<W: AsRef<OsStr>>(&mut self, word: W) -> &mut Command {
        self.arguments.push(word.as_ref().to_string_lossy().into_owned());
        self
    }

    pub fn args<W: AsRef<OsStr>, I: IntoIterator<Item = W>>(&mut self, words: I) -> &mut Command {
        for word in words {
            self.arg(word);
        }
        self
    }

    pub fn env<N: AsRef<OsStr>, V: AsRef<OsStr>>(&mut self, name: N, value: V) -> &mut Command {
        self.variables.push(format!("{}={}", name.as_ref().to_string_lossy(), value.as_ref().to_string_lossy()));
        self
    }

    pub fn env_remove<N: AsRef<OsStr>>(&mut self, name: N) -> &mut Command {
        let start = format!("{}=", name.as_ref().to_string_lossy());
        self.variables.retain(|it| !it.starts_with(&start));
        self
    }

    pub fn stdin<T: Into<Stdio>>(&mut self, _: T) -> &mut Command {
        self
    }

    pub fn stdout<T: Into<Stdio>>(&mut self, _: T) -> &mut Command {
        self
    }

    pub fn stderr<T: Into<Stdio>>(&mut self, _: T) -> &mut Command {
        self
    }

    pub fn spawn(&mut self) -> Result<Child> {
        Err(not_ported())
    }

    pub fn status(&mut self) -> Result<ExitStatus> {
        Ok(self.output()?.status)
    }

    pub fn output(&mut self) -> Result<Output> {
        let own = std::env::current_exe()?;
        if std::env::var_os("RK_CATCH").is_none() || own.to_string_lossy() != self.program.as_str() {
            return Err(not_ported());
        }
        let hex = |words: &[String]| {
            let one = |word: &String| word.bytes().map(|byte| format!("{byte:02x}")).collect::<String>();
            words.iter().map(one).collect::<Vec<String>>().join(",")
        };
        println!("\n\u{1}run {} {}", hex(&self.arguments), hex(&self.variables));
        let mut input = std::io::stdin().lock();
        let mut line = String::new();
        input.read_line(&mut line)?;
        let answer = line.trim().split_once(' ').and_then(|(code, size)| Some((code.parse().ok()?, size.parse().ok()?)));
        let Some((code, size)) = answer else { return Err(Error::other("tools/rk gave no answer")) };
        let mut stdout = vec![0u8; size];
        input.read_exact(&mut stdout)?;
        Ok(Output { status: ExitStatus { code }, stdout, stderr: Vec::new() })
    }
}
