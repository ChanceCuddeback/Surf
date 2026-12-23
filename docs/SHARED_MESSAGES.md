# Shared message definitions

**Status: proposal.** Nothing of this is built yet.

## Why

Firmware and the program on the computer have to agree on names and types. Today each side
writes them down by itself, so a typo or a changed type is noticed only when the program runs.
Older projects solved this with a table of message ids, which has to be kept in step by hand.

**Goal:** every message is defined once, and the compiler checks both sides against it.

## How it looks

A small `no_std` crate that both sides use:

```rust
surf::messages! {
    /// What the pump says and hears.
    pub PUMP: Pump {
        /// In degrees Celsius.
        temperature: Stream<f32>,
        lidar: Stream<Scan<100>> = "robot/lidar", // if the name is not a Rust name
        gain: Setting<f32>,
        valve: Command<Valve, Result<(), Jammed>>,
    }
}
```

The firmware:

```rust
static GAIN: link::Setting<Raw, f32> = link::Setting::new();
static VALVE: link::Commands<Raw, Valve, Result<(), Jammed>> = link::Commands::new();

let temperature = LINK.tx(PUMP.temperature);
let gain = LINK.rx(PUMP.gain, &GAIN);
let valve = LINK.rx(PUMP.valve, &VALVE);
```

The program on the computer:

```rust
let receipt = remote.send(PUMP.valve, &Valve::Close, limit, now)?;
let answer = remote.answer_to(&receipt);              // Option<Answer<Result<(), Jammed>>>
let reading = PUMP.temperature.read(&event);          // Option<Reading<f32>>
```

## What is checked, and when

| Mistake | Noticed |
|---|---|
| typo in a name, wrong type, sending to a stream | when compiling |
| two messages with the same field name | when compiling |
| two fields with the same `= "name"` | when the device starts |
| firmware and program built from different versions | when connecting |

For the last one there is `remote.check(&PUMP)`. It compares names, kinds and types with
what the device has announced, and lists the differences, such as "gain: the device takes
f64, this program sends f32" or "the device has no valve". It needs one full round of
announcements, which takes up to a second. Messages that only the device knows are fine.

## What stays the same

- **The bytes on the wire.** A message still carries a channel number of 1 byte, which the
  device assigns when it starts. Nobody has to write that number down.
- **The viewer.** It still works with any firmware, because the device describes itself.
- **Settings and commands** keep their guarantees, such as at most once.
- **Plain names.** `LINK.tx::<f32>("temperature")` still works, for quick experiments.

`Remote::send` changes: it takes a definition in place of a name. `Remote::send_bytes` still takes
names, for programs like the viewer.

## Changing messages later

The type is part of the agreement, so changing it makes old programs incompatible. They say so
when connecting. To stay compatible, add a new message next to the old one and remove the old
one later.

## Approaches

1. **Definitions in Rust, numbers assigned at startup.** Chosen. No numbers to maintain, no
   extra tools, and it builds on what is there.
2. **postcard-rpc.** It has the same idea of shared definitions. But the commands that are
   carried out at most once, and the viewer, would have to be rebuilt on top.
3. **Protobuf.** The better choice if other languages join, or if old programs have to survive
   new fields. It needs a separate definition file and generated code.

**No hashed ids.** They are useful if a message has to be recognized without an announcement.
Here the device already sends full names and types, and comparing those says more than comparing
two hashes: it shows what is different.

## Not part of this

- **Messages between two chips.** The definitions would work there, but the sender needs `std`
  today.
- **Other languages.** If they come, a program can export the definitions, because they include
  the full types.

## How it gets tested

- Examples that must not compile: wrong type, wrong kind, unknown name, duplicate name.
- Through a simulated link: all three kinds from a definition to a definition.
- `check` against firmware with a missing, a changed and an additional message.
- The tests for commands in bad connections stay and use definitions.
- The fan controller in `demo` gets a shared crate, and a small program that uses it.
