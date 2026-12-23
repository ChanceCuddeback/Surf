//! Properties that have to hold for any input, most of all for damaged ones.
#![cfg(all(feature = "std", feature = "stream"))]

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use proptest::{collection::vec, prelude::*, sample::Index};
use surf::{
    black_box::{BlackBox, Recording},
    codec::{Codec, Rice},
    link::Receiver,
};

/// Any settings that make sense, and some that only waste space.
fn settings() -> impl Strategy<Value = Rice> {
    (
        prop_oneof![Just(1_u8), Just(2), Just(4)],
        1..=20_u8,
        0..200_u16,
        0..50_u16,
    )
        .prop_map(|(width, stride, line, before)| {
            Rice::new(width, stride)
                .with_line(line * u16::from(stride))
                .with_before(before)
        })
}

/// Random bytes, or numbers that grow slowly as those of a sensor do.
fn data() -> impl Strategy<Value = Vec<u8>> {
    prop_oneof![
        vec(any::<u8>(), 0..600),
        vec(-20..20_i16, 0..300).prop_map(|steps| {
            let mut sum = 0_i16;
            steps
                .into_iter()
                .flat_map(|step| {
                    sum = sum.wrapping_add(step);
                    sum.to_le_bytes()
                })
                .collect()
        }),
    ]
}

/// What a receiver says about a stream, in text.
fn events<'a>(pieces: impl IntoIterator<Item = &'a [u8]>) -> Vec<String> {
    let mut receiver = Receiver::new();
    let mut events = vec![];
    for piece in pieces {
        receiver.feed(piece, |event| events.push(format!("{event:?}")));
    }
    events
}

proptest! {
    #[test]
    fn compressing_loses_nothing(codec in settings(), data in data()) {
        let mut to = vec![0; data.len() * 5 + 64];
        let size = codec.encode(&data, &mut to).unwrap();
        let mut restored = vec![0; data.len()];
        prop_assert_eq!(codec.decode(&to[..size], &mut restored), Some(()));
        prop_assert_eq!(restored, data);
    }

    #[test]
    fn damaged_data_does_no_harm(data in vec(any::<u8>(), 0..300), size in 0..600_usize) {
        let _ = Rice::new(2, 1).decode(&data, &mut vec![0; size]);
        let _ = Recording::parse(&data);
    }

    #[test]
    fn a_receiver_does_not_care_how_bytes_arrive(
        data in vec(prop_oneof![2 => Just(0_u8), 5 => 0..8_u8, 3 => any::<u8>()], 0..600),
        cuts in vec(any::<Index>(), 0..10),
    ) {
        let mut cuts: Vec<_> = cuts.iter().map(|cut| cut.index(data.len() + 1)).collect();
        cuts.extend([0, data.len()]);
        cuts.sort_unstable();
        let pieces = cuts.windows(2).map(|cut| &data[cut[0]..cut[1]]);
        prop_assert_eq!(events(pieces), events([&data[..]]));
    }

    #[test]
    fn one_wrong_bit_in_a_recording_is_noticed(
        items in vec(any::<u32>(), 1..40),
        place in any::<Index>(),
        bit in 0..8,
    ) {
        let black_box = BlackBox::<CriticalSectionRawMutex, 512>::new(3);
        for item in &items {
            black_box.note(0, item);
        }
        black_box.freeze();
        let mut image = black_box.image().unwrap();
        let mut bytes = vec![0; image.size()];
        let mut done = 0;
        while done < bytes.len() {
            done += image.read(&mut bytes[done..]);
        }
        prop_assert!(Recording::parse(&bytes).is_ok());
        let place = place.index(bytes.len());
        bytes[place] ^= 1_u8 << bit;
        prop_assert!(Recording::parse(&bytes).is_err(), "byte {}", place);
    }
}
