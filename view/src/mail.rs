//! Messages that someone types or passes to the program.

use std::{
    collections::HashMap,
    io::Write,
    time::{Duration, Instant},
};

use anyhow::bail;
use crabsurf_view::{describe, describe_input, parse};
use surf::link::{Answer, Receipt, Remote};

/// Messages on their way to the device.
pub(crate) struct Mail {
    pub(crate) remote: Remote,
    limit: Duration,
    sent: HashMap<Receipt, String>,
    /// Something was not carried out.
    pub(crate) failed: bool,
}

impl Mail {
    /// The device must not start with a message after `limit`.
    pub(crate) fn new(limit: Duration) -> Self {
        Self {
            remote: Remote::new(),
            limit,
            sent: HashMap::new(),
            failed: false,
        }
    }

    pub(crate) fn inputs(&self) -> String {
        let inputs = self.remote.inputs().map(describe_input);
        let inputs: Vec<_> = inputs.map(|input| format!("  {input}\n")).collect();
        if inputs.is_empty() {
            "the device takes no messages\n".into()
        } else {
            format!("the device takes:\n{}", inputs.concat())
        }
    }

    /// Sends a message such as `gain 0.5`.
    pub(crate) fn send(&mut self, line: &str) -> anyhow::Result<()> {
        let (name, value) = line
            .trim()
            .split_once(' ')
            .unwrap_or_else(|| (line.trim(), ""));
        let Some(input) = self.remote.inputs().find(|input| input.name == name) else {
            bail!("there is no input {name}. {}", self.inputs().trim_end());
        };
        let bytes = parse(&input.schema, value)?;
        let now = Instant::now();
        let receipt = self.remote.send_bytes(name, bytes, self.limit, now)?;
        self.sent.insert(receipt, line.trim().into());
        Ok(())
    }

    /// Writes what is due, and prints the answers that have come in.
    pub(crate) fn exchange(&mut self, to: &mut dyn Write) -> std::io::Result<()> {
        let due = self.remote.due(Instant::now());
        if !due.is_empty() {
            to.write_all(&due)?;
            to.flush()?;
        }
        while let Some((receipt, answer)) = self.remote.answer() {
            let message = self.sent.remove(&receipt).unwrap_or_default();
            let result = if let Answer::Done(reply) = &answer {
                reply.value().map(|value| describe(&value))
            } else {
                self.failed = true;
                None
            };
            match result.filter(|result| !result.is_empty()) {
                Some(result) => println!("{message}: {result}"),
                None => println!("{message}: {answer}"),
            }
        }
        Ok(())
    }
}
