// SPDX-License-Identifier: Apache-2.0
//! `std::process::Command`, which Rattle lacks, for a test that starts its own program again.
//!
//! The test asks `tools/rk`, which started it, to run the program with other arguments and variables, and
//! reads the answer from its standard input. The new process's two outputs come back as one, as its
//! standard output. Without `tools/rk` there is nobody to ask, so the test fails.
//!
//! Under `rustc` it is `std`'s `Command`.

#[cfg(panic = "unwind")]
pub use std::process::{Command, ExitStatus, Output};

#[cfg(not(panic = "unwind"))]
pub use asked::{Command, ExitStatus, Output};

#[cfg(not(panic = "unwind"))]
mod asked {
    use std::fmt::{Display, Formatter};
    use std::io::{BufRead, Error, Read, Result};

    pub struct Command {
        words: Vec<String>,
        variables: Vec<String>,
    }

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub struct ExitStatus {
        code: i32,
    }

    #[derive(Clone, Debug, PartialEq, Eq)]
    pub struct Output {
        pub status: ExitStatus,
        pub stdout: Vec<u8>,
        pub stderr: Vec<u8>,
    }

    impl ExitStatus {
        pub fn success(&self) -> bool {
            self.code == 0
        }

        pub fn code(&self) -> Option<i32> {
            (self.code >= 0).then_some(self.code)
        }
    }

    impl Display for ExitStatus {
        fn fmt(&self, f: &mut Formatter<'_>) -> std::fmt::Result {
            if self.code < 0 { write!(f, "signal: {}", -self.code) } else { write!(f, "exit status: {}", self.code) }
        }
    }

    impl Command {
        /// `program` must be the test's own.
        pub fn new<P: AsRef<std::path::Path>>(program: P) -> Command {
            assert_eq!(std::env::current_exe().ok().as_deref(), Some(program.as_ref()), "only the test's own program can run");
            Command { words: Vec::new(), variables: Vec::new() }
        }

        pub fn arg<W: AsRef<str>>(&mut self, word: W) -> &mut Command {
            self.words.push(word.as_ref().to_owned());
            self
        }

        pub fn args<W: AsRef<str>, I: IntoIterator<Item = W>>(&mut self, words: I) -> &mut Command {
            for word in words {
                self.arg(word);
            }
            self
        }

        pub fn env<V: AsRef<str>>(&mut self, name: &str, value: V) -> &mut Command {
            self.variables.push(format!("{name}={}", value.as_ref()));
            self
        }

        pub fn status(&mut self) -> Result<ExitStatus> {
            Ok(self.output()?.status)
        }

        pub fn output(&mut self) -> Result<Output> {
            if std::env::var_os("RK_CATCH").is_none() {
                return Err(Error::other("only tools/rk can start a process for a test"));
            }
            let hex = |words: &[String]| {
                let one = |word: &String| word.bytes().map(|byte| format!("{byte:02x}")).collect::<String>();
                words.iter().map(one).collect::<Vec<String>>().join(",")
            };
            println!("\n\u{1}run {} {}", hex(&self.words), hex(&self.variables));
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
}
