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
| `Verdict` | surprise and lean for every sensor |
| a list of more than 16 numbers, a `Block` | a bar chart |
| a `Batch` | its readings, each at its own time |
| a `Pose` | three arrows in space |
| a `Scan`, a `Cloud` | points in space |
| any other struct | its fields, one by one |
| timestamps that may be off | the possible error in milliseconds |

Lost, dropped and damaged data is logged as well.

To show a black box recording, use the viewer as a library, because a recording does not
describe its types. See the documentation of `crabsurf_view`.

## Compression

A channel can use any algorithm: `LINK.tx("status").with(Heatshrink)`. To add one, implement
`surf::codec::Codec` for it: an id, a function to compress and one to restore. Give the
same type to `Receiver::with` on the computer. Rules:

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
let tx = LINK.tx::<Batch<[i16; 3], 32>>("acceleration").with(Batch::<[i16; 3], 32>::CODEC);
let packer = Batcher::new(Duration::from_millis(100)).with_scale(9.81 / 2048.0);
launch!(spawner, pack = Rider::new(ACCELERATION.rx().unwrap(), packer, tx));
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
launch!(spawner, scan = Rider::new(
    BEAMS.rx().unwrap(),
    Scanner::<100>::new(0.001),                          // ranges in mm
    LINK.tx("robot/lidar").with(Scan::<100>::CODEC),
));
LINK.tx("robot").send(&Sample::new(now, Pose::from(isometry)));   // say, 50 times per second
```

**Names connect things.** The viewer moves everything whose name starts with `robot/` along
with the poses of `robot`. If the scanner is not in the middle of the robot, send where it is
as `robot/mount` once, and the scans as `robot/mount/lidar`.

**Every point has its own time.** A scanner needs 100 ms for a turn, and at 1 m/s the robot
moves 10 cm meanwhile. So the viewer calculates where the robot was at each point, from the
poses before and after. In the demo, 95% of the points are then within 17 mm of the
true walls, with 10 mm of noise per range. With one position per turn it would be 128 mm.
On the device, `Scan::positions` does the same from speed and turning.

This is only as good as the timestamps and poses. If the poses drift, so does the picture.

**3D scanners** use `Cloud`, one for each packet, with `Cloud::codec(16)` for 16 lasers. A
cloud has a single timestamp, so keep the packets short. A point takes 6 bytes before
compression, or 8 with brightness, so a packet of 384 points needs a `FRAME` of 2560 bytes.

## What fits through the wire

| Stream | Uncompressed |
|---|---|
| 2D lidar, 1080 points, 10 scans per second | 0.02 MB/s |
| 3D lidar, 300 000 points per second | 1.8 MB/s |
| 320 x 240 gray, 30 images per second | 2.3 MB/s |
| 640 x 480 color, 30 images per second | 18 MB/s |

USB at full speed, which most microcontrollers have, carries less than 1.5 MB/s. A serial
port at 921 600 baud carries 0.09 MB/s.

An image does not fit into the memory of many chips, and never into one frame of the link. So
images will be sent in strips of a few lines, compressed one by one.

## Messages to the device

**Status: proposal.** The format is ready for it, and nothing else is built.

**A message is an input, and a rider is the hook.** Your code reacts to messages the way it
reacts to sensors, so everything that works for riders works here: guards, recording,
replay and tests.

```rust
let gain = LINK.rx::<Gain>("gain");       // a `Source`, like a wave
launch!(spawner, tune = Rider::new(gain, CheckGain, GAIN.tx()));

LINK.listen(&mut usb_rx).await;           // next to `LINK.run`
```

For the simplest cases there will be a shortcut that calls a function for every message.

**The device says what it accepts.** It announces receiving channels with name and type, like
the others. The computer looks a channel up by name and refuses to send a wrong type. A
program that was built for older firmware fails with a clear message instead of
sending nonsense.

**Two kinds of message,** because they fail differently:

| | Setting | Command |
|---|---|---|
| Example | gain = 0.5 | open the valve |
| If two arrive | the newer one counts | both count, in order |
| If one gets lost | send the current one again | it must be noticed and repeated |
| Built on | `Latest` | `Queue`, with a number and an answer |

A command carries a number. The device answers when a rider has handled it, with the result.
The computer repeats it until then, and the device recognizes repetitions by the number, so
that a valve is never opened twice.

**Safety rules**

- A command has a time limit. One that was stuck somewhere for ten seconds is not carried out.
- A message can trip a `Halt`, but no message can clear it.
- Values are checked by a rider before they reach an actuator. Coming from the computer
  does not make them right.
- The link has no passwords or encryption. Anyone who can connect can send. On a network,
  protect the connection itself, for example with TLS.

## Still open

- **Speed on real chips.** Not measured yet.
- **Black box.** It stores samples uncompressed. Recording batches in place of single samples
  saves some of the overhead, but the codec is not used there yet.
