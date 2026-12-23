# Shared message definitions

**Status: done.** The fan controller in `demo` uses it, with two programs on the computer.

## Why

Firmware and the program on the computer have to agree on names and types. If each
side writes them down by itself, a typo or a changed type is noticed only when the program runs.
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
        runs: State<bool>,                        // repeated for those who connect late
        lidar: Stream<Scan<100>> = "robot/lidar", // if the name is not a Rust name
        gain: Setting<f32>,
        valve: Command<Valve, Result<(), Jammed>>,
    }
}
```

The firmware:

```rust
static RUNS: link::State<bool> = link::State::new(false);
static GAIN: link::Setting<f32> = link::Setting::new(0.5);
static VALVE: link::Commands<Valve, Result<(), Jammed>> = link::Commands::new();

let temperature = LINK.tx(PUMP.temperature);
LINK.show(PUMP.runs, &RUNS);
let gain = LINK.rx(PUMP.gain, &GAIN);
let valve = LINK.rx(PUMP.valve, &VALVE);
```

The program on the computer:

```rust
let mut pump = Client::tcp(address, &PUMP)?;          // compares the definitions
let receipt = pump.send(PUMP.valve, &Valve::Close, limit)?;
pump.poll(|event| {
    let reading = PUMP.temperature.read(event);       // Option<Reading<f32>>
})?;
let answer = pump.answer_to(receipt);                 // Option<Answer<Result<(), Jammed>>>
```

## What is checked, and when

| Mistake | Noticed |
|---|---|
| typo in a name, wrong type, sending to a stream | when compiling |
| two messages in the same direction with the same name | when compiling |
| firmware and program built from different versions | when connecting |

A `Client` does the last one when it connects, with `Remote::check`. That compares names, kinds and types with
what the device has announced, and lists the differences, such as "gain: f64 on the device, f32
in this program" or "valve: the device does not have it". It needs one full round of
announcements, which takes up to a second. Messages that only the device knows are fine. It
cannot tell a `State` from a `Stream`, because the device describes both in the same way.

## What stays the same

- **The bytes on the wire.** A message still carries a channel number of 1 byte, which the
  device assigns when it starts. Nobody has to write that number down. The only addition is a
  short record that ends each round of announcements.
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

## The demo

| Folder | What it is |
|---|---|
| `demo/messages` | the definitions, used by all others |
| `demo` | the firmware: `cargo run` |
| `demo/computer` | `cargo run --bin subscriber`, the short one to copy from |
| | `cargo run --bin plotter`, a live plot in the terminal that is controlled with keys |

Start each one in its own terminal, all in the `demo` folder. Rerun works as before: run
`cargo run -- tcp:127.0.0.1:9870` in `view`.

## Good to know

- `read` also works for a `State` and a `Setting`. It yields a value when that has changed, and
  once after connecting.
- `Stream::read` gives you values that own their data. A `Strip` of a camera image borrows it, so
  use the viewer for images, or read the event yourself.
- A `Remote` keeps up to 1000 answers that nobody has asked for.
