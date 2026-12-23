//! Messages that someone types or passes to the program.

use std::{
    collections::HashMap,
    time::{Duration, Instant},
};

use anyhow::bail;
use crabsurf_view::{describe, describe_input, parse};
use surf::link::{Answer, Receipt, Remote};

/// Messages on their way to the device.
pub(crate) struct Mail {
    limit: Duration,
    sent: HashMap<Receipt, String>,
    /// Something was not carried out.
    pub(crate) failed: bool,
}

impl Mail {
    /// The device must not start with a message after `limit`.
    pub(crate) fn new(limit: Duration) -> Self {
        Self {
            limit,
            sent: HashMap::new(),
            failed: false,
        }
    }

    /// Sends a message such as `gain 0.5`.
    pub(crate) fn send(&mut self, line: &str, to: &mut Remote) -> anyhow::Result<()> {
        let (name, value) = line
            .trim()
            .split_once(' ')
            .unwrap_or_else(|| (line.trim(), ""));
        let Some(input) = to.inputs().find(|input| input.name == name) else {
            bail!("there is no input {name}. {}", inputs(to).trim_end());
        };
        let bytes = parse(&input.schema, value)?;
        let now = Instant::now();
        let receipt = to.send_bytes(name, bytes, self.limit, now)?;
        self.sent.insert(receipt, line.trim().into());
        Ok(())
    }

    /// Prints the answers that have come in.
    pub(crate) fn answers(&mut self, from: &mut Remote) {
        while let Some((receipt, answer)) = from.answer() {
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
    }
}

/// What the device takes, one line each.
pub(crate) fn inputs(remote: &Remote) -> String {
    let inputs = remote.inputs().map(describe_input);
    let inputs: Vec<_> = inputs.map(|input| format!("  {input}\n")).collect();
    if inputs.is_empty() {
        "the device takes no messages\n".into()
    } else {
        format!("the device takes:\n{}", inputs.concat())
    }
}
