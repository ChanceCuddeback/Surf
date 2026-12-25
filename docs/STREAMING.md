# Streaming

How data gets from a device to your screen, how to plug in compression, and how messages in
the other direction will work.

```text
 device                                               computer
 rider ──▶ LINK.tx("speed") ──▶ buffer ──▶ USB, serial, ──▶ Receiver ──▶ Painter ──▶ Rerun
              │ codec                       network            │ codec
              └ never waits                                   └ knows types from the stream
```

## Try it

```sh
cd demo && cargo run                        # terminal 1
cd view && cargo run -- tcp:127.0.0.1:9870  # terminal 2
```

Without Rerun, `cargo run --bin plotter` in `demo` draws a live plot in the terminal.

The viewer needs Rerun 0.40.0: `cargo install rerun-cli@0.40.0 --locked` or
`pip install rerun-sdk==0.40.0`. Without it, add `--save out.rrd` and open the file later or
elsewhere. For a real device use `serial:/dev/ttyACM0` or similar.

## What the viewer shows

It learns the name and type of every channel from the stream, so it works with firmware that
it has never seen.

| Value | Picture |
|---|---|
| numbers and `bool` | a line |
| `Uncertain`, filter estimates | a line between two thin ones, 2 standard deviations away |
| enums, text | a log entry whenever it changes |
| a `Warning` | a log entry, as an alarm when it begins |
| `Verdict` | surprise and lean for every sensor |
| a list of more than 16 numbers, a `Block` | a bar chart |
| a `Batch` | its readings, each at its own time |
| a `Pose` | three arrows in space |
| a `Scan`, a `Cloud` | points in space |
| `Strip`s | images |
| any other struct | its fields, one by one |
| timestamps that may be off | the possible error in milliseconds |

Lost, dropped and damaged data is logged as well.

To show a black box recording, use the viewer as a library, because a recording does not
describe its types. See the documentation of `crabsurf_view`.

## Compression

A channel can use any algorithm: `LINK.tx("status").with(Heatshrink)`. To add one, implement
`surf::codec::Codec` for it: an id, a function to compress and one to restore. Give the
same type to `Client::with_codec` on the computer. Rules:

- Every block stands alone, since blocks can get lost.
- A block that does not get smaller is sent as it is.
- A receiver that does not know a codec skips those channels and shows the rest.

### For sensors: `Rice`

It predicts each number from its neighbors and stores only the difference, in as few bits as
recent differences needed. Nothing is lost. On simulated, noisy sensors this much remained:

| Data | LZ4 | Deflate | `Rice` |
|---|---|---|---|
| 2D lidar, 16 bit, one scan | 100% | 74% | 43% |
| 2D lidar, sectors of 120 points with angles | | | 31% |
| 3D lidar, 16 lasers, 384 points | | | 29% |
| camera, gray, strips of 16 lines | 100% | 71% | 49% |

A single small sample has nothing to compare with, so collect some first:

- `Batcher` turns samples into a `Batch` and keeps the exact timestamp of each. Readings of a
  simulated motion sensor (3 x 16 bit, 1000 per second) take 4.5 bytes each in batches of
  32, and 16 bytes one by one.
- `Block` holds some lines of an image, or any other list.
- `Quantize` turns floats into integers, with an error of at most half a step that you choose.
  The last digits of a float are noise, and noise cannot be compressed.

```rust
launch!(spawner, pack = Rider::new(
    ACCELERATION.rx(),
    Batcher::<_, 32>::new(Duration::from_millis(100)).with_scale(9.81 / 2048.0),
    LINK.tx("acceleration").with(Batch::<[i16; 3], 32>::CODEC),
));
```

The viewer unpacks all of this by itself and shows real units at the right times.

A whole sample has to fit into a frame, before compression. Sending needs twice the size of
a frame as stack.

### For text: `Heatshrink`

Also good for values that repeat. It hardly shrinks noisy readings.

## Laser scanners

`surf::lidar` sends scans in sectors of about 100 points, which fit into the usual frame of
512 bytes. The viewer puts them together.

```rust
let mut scan = Scan::<100>::new(0.001, turn);                     // ranges in mm
for beam in beams {
    scan.push(beam);
}
let scan = Sample::new(start, scan.with_duration(duration));
LINK.tx("robot/lidar").with(Scan::<100>::CODEC).send(&scan);
LINK.tx("robot").send(&Sample::new(now, Pose::from(isometry)));   // say, 50 times per second
```

**Names connect things.** The viewer moves everything whose name starts with `robot/` along
with the poses of `robot`. If the scanner is not in the middle of the robot, send where it is
as `robot/mount` once, and the scans as `robot/mount/lidar`.

**Every point has its own time.** A scanner needs 100 ms for a turn, and at 1 m/s the robot
moves 10 cm meanwhile. So the viewer calculates where the robot was at each point, from the
poses before and after. In the demo, 95% of the points are then within 17 mm of the
true walls, with 10 mm of noise per range. With one position per turn it would be 128 mm.
On the device, `demo/robot` does the same from speed and turning. It also has a rider that collects the beams.

This is only as good as the timestamps and poses. If the poses drift, so does the picture.

**3D scanners** use `Cloud`, one for each packet, with `Cloud::codec(16)` for 16 lasers. A
cloud has a single timestamp, so keep the packets short. A point takes 6 bytes before
compression, or 8 with brightness, so a packet of 384 points needs a `FRAME` of 2560 bytes.

## Cameras

`surf::camera` sends images in strips of a few lines, and the viewer puts them together.

```rust
static LINK: Link<16_384, 3_072> = Link::new(1);

let shot = Shot::new(320, 240, Pixels::Gray).with_line_time(Duration::from_micros(60));
let tx = LINK.tx::<Strip>("camera").with(shot.codec());
let start = camera.capture(&mut buffer).await;       // your driver
shot.send(number, &Sample::new(start, &buffer), &tx, Duration::from_millis(50)).await;
```

**Images wait, everything else does not.** All channels share one buffer, and an image would
push out the rest. So strips wait until there is room and a quarter of the buffer is still
free. If that takes too long, the rest of the image is left out. The same works for
any other large data, with `LinkTx::offer`. Only the task that sends the image waits.

**If strips are missing,** the viewer shows the image with black gaps and says so. An
incomplete JPEG is not shown.

**Which format?** This much remains of a simulated image with 2 steps of noise in every
number, without losing anything:

| Format | Bytes per pixel | `FRAME` 512 | 1536 | 3072 |
|---|---|---|---|---|
| gray | 1 | 61% | 51% | 49% |
| YUYV (color) | 2 | 62% | 54% | 51% |
| RGB565 (color) | 2 | 80% | 75% | 73% |
| RGB | 3 | 61% | 55% | 50% |

- Most small cameras offer both YUYV and RGB565. Take YUYV.
- Larger frames compress better, because each number is compared with the line above. They
  cost stack: sending takes twice the size of a frame.
- If the camera can deliver JPEG, take that for video. It loses some detail, but is much
  smaller, and the chip has nothing to compress. Leave out `.with(shot.codec())` then.

**Rolling shutter.** Most small cameras expose one line after the other. State the time per line,
and each strip has the time of its first line. The viewer shows an image at the time of its
first line and does not straighten it.

## What fits through the wire

| Stream | Uncompressed |
|---|---|
| 2D lidar, 1080 points, 10 scans per second | 0.02 MB/s |
| 3D lidar, 300 000 points per second | 1.8 MB/s |
| 320 x 240 gray, 30 images per second | 2.3 MB/s |
| 640 x 480 color, 30 images per second | 18 MB/s |

USB at full speed, which most microcontrollers have, carries less than 1.5 MB/s. A serial
port at 921 600 baud carries 0.09 MB/s.

## Values that hold

A sample is sent once. Whoever connects later has missed it, and so has everybody if it gets lost.
For values that hold until they change, there is `State`:

```rust
static RUNS: State<bool> = State::new(false);

LINK.show("motor", &RUNS); // once, at the start
RUNS.set(true);            // from anywhere, or as the output of a rider
```

- Every change is sent at once. The newest value is repeated about once per second, with the time
  since when it holds. So a lost change is repaired within a second.
- A program gets each change as one event, `Event::Sample`, no matter how often it is repeated.
  The repeats are `Event::Unchanged`.
- Settings report their value in the same way, as `Event::Setting`, whoever has changed them.
- The viewer draws them as steps. Settings are below `settings/`.
- Older viewers skip the repeats and show the rest as before.
- Every state costs its size plus about 12 bytes per second. Keep them small.
- Timestamps must not go backwards, or a repeat may be taken for an old value.

This was tested with 300 simulated devices whose connection lost 30% of all frames. After a second
without losses, every listener knew the right values, and none had heard something twice.

For a fault, let a rider pass on why a `Halt` was tripped:
`Rider::new(&HALT, map(Some), &FAULT)` with a `State<Option<Fault>>`.

## Messages to the device

A computer can change settings and give commands. On the device they arrive as a source, so a
rider reacts to a message the way it reacts to a sensor.

```rust
static GAIN: Setting<f32> =
    Setting::new(0.5).checked(|gain| (0.0..=2.0).contains(gain));
static VALVE: Commands<Valve, Result<(), Jammed>> = Commands::new();

launch!(spawner, tune = Rider::new(LINK.rx("gain", &GAIN), Pass, CONTROLLER));
launch!(spawner, valve[pins: Pins] = Rider::new(LINK.rx("valve", &VALVE), Pass, pins)
    .guarded_by(&HALT));

LINK.connect(&mut usb_tx, &mut usb_rx).await; // both directions, until the cable is unplugged
```

**If a function is enough,** no rider is needed. What it returns is the answer:

```rust
VALVE.serve(async |valve| pins.turn(valve).await).await
```

**From the computer,** type `gain 0.5` or `valve {"Open": {"percent": 40}}` while the viewer
runs. An empty line shows what the device takes. For scripts there is `--send`:

```sh
cargo run -- serial:/dev/ttyACM0 --send "gain 0.5" "valve Close"
```

In your own program, use `surf::link::Client`. Define the messages once for both sides, and the
compiler checks names and types. See [SHARED_MESSAGES.md](SHARED_MESSAGES.md).

```rust
let mut pump = Client::connect(port, &PUMP)?;               // or `Client::tcp(address, &PUMP)`
let answer = pump.ask(PUMP.valve, &Valve::Close, limit, |_| {})?;
```

- `connect` compares the definitions with those of the device. What arrives meanwhile comes with
  the first `poll`.
- `poll` hands over what has arrived and sends what is due. Call it all the time.
- `send` does not wait, and `answer_to` gives you the answer later. `ask` waits for it.
- The port has to give up reading after about 20 ms. `Client::tcp` sets that. `surf::port` opens other ones that do
  it: `Client::connect(port::serial("/dev/ttyACM0", 115_200)?, &PUMP)?`, with the feature `serial`.
- If the cable was unplugged, put a new port in place: `*pump.port_mut() = port`.
- For async programs, `Receiver` and `Remote` do the same without any input or output.

### Settings and commands

| | `Setting` | `Commands` |
|---|---|---|
| Example | gain = 0.5 | open the valve |
| If two arrive | the newer one counts | both count, in order |
| "Done" means | the value was accepted | a rider has carried it out |
| Answer | none | any type you like |

Both are sent again until there is an answer.

### What the answer means

| Answer | Meaning |
|---|---|
| done | it happened once |
| not done | it did not happen and never will |
| started | a rider took it and stopped halfway, for example because of a fault |
| unknown | it happened once or not at all, so have a look before you send it again |

"Unknown" cannot be avoided. If the device loses power right after it opened a valve, nobody can
tell the computer.

### Why a valve never opens twice

- **Numbers.** Every message has a number that is used once. The device remembers the highest
  one from each computer, for the last four of them. It repeats the answer to a copy, but not the action.
- **Time limits.** Every message says when it expires, by the clock of the device. One that
  was stuck in a buffer for ten seconds is not carried out.
- **Restarts.** A computer has to join before it can send. Every message repeats what the
  device said then, and that is different after a restart. So nothing from before a restart
  counts, even if it was still in a cable's buffer.

This was tested with 1.4 million simulated commands from up to six computers, over
connections that lose, damage, delay and repeat data, to a device that restarts at any moment. No
answer contradicted what had happened.

It relies on one thing: a restarted device must not let the same computer join at exactly the
same clock tick as in the run before.

### Safety rules

- **A message can stop the device, but not start it again.** Let a rider trip a `Halt` when it
  gets a certain command. Nothing can clear it, so commands after that are refused.
- **Check settings** with `Setting::checked`. Coming from the computer does not make a
  value right.
- **Notice silence.** For anything that moves or heats, send a setting regularly and use
  `trip_if_idle` on the guarded rider. If the computer or the cable fails, the output becomes safe.
- **There are no passwords and no encryption.** Anyone who can connect can send. On a network,
  protect the connection itself, for example with TLS.

### Good to know

- After a restart, a setting has its default again. `get` gives you that. A rider that listens to
  a setting only gets what a computer sends.
- If nothing is a good default, use an `Option`: `Setting::new(None)`.
- `CAP` is the number of commands that can wait. A finished one also keeps its place until its
  time limit or until the next one from the same computer. If several computers send
  commands, use short time limits.
- `LINK.connect` needs the size of a frame as memory for messages. To save some, use `LINK.run` and
  `LINK.listen` side by side. The buffer for `listen` has to be as large as the largest message, plus
  48 bytes.
- The black box does not record messages by itself. Record what your rider makes of them.

## A computer as the device

Riders can also run on a computer, such as the one inside of a robot. There, `surf::port` has connections for
the link. Threads do the waiting, so they never hold up a rider.

```rust
let port = Port::listen(TcpListener::bind("0.0.0.0:9870")?)?;
let (to, from) = port.count_lost(&LOST).split();
LINK.connect(to, from).await; // does not end, because the port connects again by itself
```

| | Who connects | If the connection is lost |
|---|---|---|
| `Port::listen(listener)` | any number of programs, at any time | the others do not notice |
| `Port::connect(address)` | the device, to one program | tries again once per second. The same if the other program has taken nothing for 30 s. |
| `Port::udp(socket)` | nobody, both know the address of the other | nobody can tell, and it goes on when the other is back |
| `Port::serial(path, baud)`, with the feature `serial` | the cable | opens it again once it is back |

- **What gets lost.** With a single connection that is too slow, the link drops its oldest records and says so. With
  `listen`, each program has its own queue of 256 frames. Only the one that is too slow misses frames, and
  `count_lost` counts them, and also those that still waited when a program left.
- **UDP** sends each frame as one datagram. If one is lost, the receiver reports a gap and the next one is not
  late. If two are swapped, the receiver takes that for a restart of the device, and skips samples for up to a second. So
  use it in a network of your own, for example over a radio, and not across the internet.
- Programs that listen over UDP or a serial port use `port::udp` or `port::serial` with `Client::connect`. The viewer
  cannot do UDP yet.

## Still open

- **Speed on real chips.** Not measured yet.
- **Black box.** It stores samples uncompressed. Recording batches in place of single samples
  saves some of the overhead, but the codec is not used there yet.
