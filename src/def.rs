//! Messages that are defined once, for the firmware and for the programs that talk to it.
//!
//! Put them into a small `no_std` crate that both sides use:
//!
//! ```
//! surf::messages! {
//!     /// What the pump says and hears.
//!     pub PUMP: Pump {
//!         /// In degrees Celsius.
//!         temperature: Stream<f32>,
//!         pressure: Stream<f32> = "pump/pressure", // if the name is not a Rust name
//!         runs: State<bool>,
//!         gain: Setting<f32>,
//!         turns: Command<u16, bool>,
//!     }
//! }
//! ```
//!
//! | Kind | Direction | On the device |
//! |---|---|---|
//! | [`Stream<T>`](Stream) | from the device | [`Link::tx`](crate::link::Link::tx) |
//! | [`State<T>`](State) | from the device, repeated for those who connect late | [`Link::show`](crate::link::Link::show) with a [`link::State`](crate::link::State) |
//! | [`Setting<T>`](Setting) | to the device, the newest counts. Reported to everyone. | [`Link::rx`](crate::link::Link::rx) with a [`link::Setting`](crate::link::Setting) |
//! | [`Command<T, R>`](Command) | to the device, answered with `R` | [`Link::rx`](crate::link::Link::rx) with [`link::Commands`](crate::link::Commands) |
//!
//! ```no_run
//! # use std::time::{Duration, Instant};
//! # use surf::link::{Commands, Event, Link, Remote, SendError};
//! # surf::messages! {
//! #     pub PUMP: Pump { temperature: Stream<f32>, turns: Command<u16, bool> }
//! # }
//! # static LINK: Link<8_192> = Link::new(7);
//! # static TURNS: Commands<u16, bool> = Commands::new();
//! # #[cfg(feature = "std")]
//! # fn both(event: Event<'_>, remote: &mut Remote, limit: Duration, now: Instant) -> Result<(), SendError> {
//! let temperature = LINK.tx(PUMP.temperature);                      // firmware
//! let turns = LINK.rx(PUMP.turns, &TURNS);
//!
//! let reading = PUMP.temperature.read(&event);                      // computer
//! let receipt = remote.send(PUMP.turns, &3, limit, now)?;
//! # Ok(())
//! # }
//! ```
//!
//! # What the compiler finds
//!
//! A value of the wrong type:
//!
//! ```compile_fail,E0308
//! surf::messages! { pub PUMP: Pump { gain: Setting<f32> } }
//! fn f(remote: &mut surf::link::Remote, limit: std::time::Duration, now: std::time::Instant) {
//!     let _ = remote.send(PUMP.gain, &true, limit, now);
//! }
//! ```
//!
//! A message in the wrong direction:
//!
//! ```compile_fail,E0277
//! surf::messages! { pub PUMP: Pump { temperature: Stream<f32> } }
//! fn f(remote: &mut surf::link::Remote, limit: std::time::Duration, now: std::time::Instant) {
//!     let _ = remote.send(PUMP.temperature, &1.0, limit, now);
//! }
//! ```
//!
//! A storage of the wrong type on the device:
//!
//! ```compile_fail,E0277
//! surf::messages! { pub PUMP: Pump { gain: Setting<f32> } }
//! static GAIN: surf::link::Setting<u8> = surf::link::Setting::new(1);
//! fn f(link: &surf::link::Link<1024>) {
//!     link.rx(PUMP.gain, &GAIN);
//! }
//! ```
//!
//! A name that is used twice:
//!
//! ```compile_fail,E0080
//! surf::messages! { pub PUMP: Pump { a: Setting<f32>, b: Command<u8> = "a" } }
//! ```
//!
//! With everything right, this compiles:
//!
//! ```
//! surf::messages! { pub PUMP: Pump { gain: Setting<f32>, gain_now: Stream<f32> = "gain" } }
//! static GAIN: surf::link::Setting<f32> = surf::link::Setting::new(1.0);
//! fn f(
//!     link: &surf::link::Link<1024>,
//!     remote: &mut surf::link::Remote,
//!     limit: std::time::Duration,
//!     now: std::time::Instant,
//! ) {
//!     link.rx(PUMP.gain, &GAIN);
//!     link.tx(PUMP.gain_now);
//!     let _ = remote.send(PUMP.gain, &1.0, limit, now);
//! }
//! ```
//!
//! # Firmware from another version
//!
//! The compiler cannot see what is on the device. [`Remote::check`](crate::link::Remote::check)
//! compares the definitions with what the device says about itself.
//!
//! The type is part of the agreement, so changing it makes older programs incompatible. To
//! avoid that, add a new message next to the old one.

use core::marker::PhantomData;

use postcard_schema::{Schema, schema::NamedType};

macro_rules! definition {
    ($(#[$meta:meta])* $name:ident<$($type:ident $(= $default:ty)?),+>, $stream:literal) => {
        $(#[$meta])*
        pub struct $name<$($type $(= $default)?),+> {
            name: &'static str,
            types: PhantomData<fn() -> ($($type,)+)>,
        }

        impl<$($type),+> $name<$($type),+> {
            /// A definition outside of [`messages!`](crate::messages), for quick experiments.
            pub const fn new(name: &'static str) -> Self {
                Self {
                    name,
                    types: PhantomData,
                }
            }

            /// The name under which the device announces it.
            pub const fn name(&self) -> &'static str {
                self.name
            }

            #[doc(hidden)]
            pub const fn key(&self) -> (&'static str, bool) {
                (self.name, $stream)
            }
        }

        impl<$($type),+> Clone for $name<$($type),+> {
            fn clone(&self) -> Self {
                *self
            }
        }

        impl<$($type),+> Copy for $name<$($type),+> {}

        impl<$($type),+> From<&'static str> for $name<$($type),+> {
            fn from(name: &'static str) -> Self {
                Self::new(name)
            }
        }

        impl<$($type),+> core::fmt::Debug for $name<$($type),+> {
            fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
                f.debug_tuple(stringify!($name)).field(&self.name).finish()
            }
        }
    };
}

definition! {
    /// Values that the device sends.
    Stream<T>, true
}
definition! {
    /// A value of the device that holds until it changes. Those who connect late get it too.
    State<T>, true
}
definition! {
    /// A value that a computer can change. Only the newest counts.
    Setting<T>, false
}
definition! {
    /// Something that a computer can ask for. The answer is an `R`.
    Command<T, R = ()>, false
}

/// What a definition says about a message.
#[derive(Clone, Copy, Debug)]
pub struct Description {
    /// The name under which the device announces it.
    pub name: &'static str,
    /// Which kind of message it is.
    pub kind: MessageKind,
    /// The type of its values.
    pub schema: &'static NamedType,
    /// The type of the answers. The empty type if there are none.
    pub answer: &'static NamedType,
}

/// The kinds of messages.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MessageKind {
    /// See [`Stream`].
    Stream,
    /// See [`State`].
    State,
    /// See [`Setting`].
    Setting,
    /// See [`Command`].
    Command,
}

/// A message of any kind.
pub trait Definition {
    /// What it is.
    fn describe(&self) -> Description;
}

impl<T: Schema> Definition for Stream<T> {
    fn describe(&self) -> Description {
        Description {
            name: self.name,
            kind: MessageKind::Stream,
            schema: T::SCHEMA,
            answer: <()>::SCHEMA,
        }
    }
}

impl<T: Schema> Definition for State<T> {
    fn describe(&self) -> Description {
        Description {
            name: self.name,
            kind: MessageKind::State,
            schema: T::SCHEMA,
            answer: <()>::SCHEMA,
        }
    }
}

impl<T: Schema> Definition for Setting<T> {
    fn describe(&self) -> Description {
        Description {
            name: self.name,
            kind: MessageKind::Setting,
            schema: T::SCHEMA,
            answer: <()>::SCHEMA,
        }
    }
}

impl<T: Schema, R: Schema> Definition for Command<T, R> {
    fn describe(&self) -> Description {
        Description {
            name: self.name,
            kind: MessageKind::Command,
            schema: T::SCHEMA,
            answer: R::SCHEMA,
        }
    }
}

/// A message that a computer can send: a [`Setting`] or a [`Command`].
#[diagnostic::on_unimplemented(message = "the device does not take messages of this kind")]
pub trait ToDevice: Definition {
    /// What to send.
    type Value;
    /// What comes back.
    type Answer;
}

impl<T: Schema> ToDevice for Setting<T> {
    type Value = T;
    type Answer = ();
}

impl<T: Schema, R: Schema> ToDevice for Command<T, R> {
    type Value = T;
    type Answer = R;
}

/// Everything that is defined in one [`messages!`](crate::messages).
pub trait Messages {
    /// Calls `f` for every message.
    fn each(&self, f: &mut dyn FnMut(Description));
}

/// For [`messages!`](crate::messages) only. It can change in any version.
#[doc(hidden)]
pub mod __private {
    /// Makes the compiler stop if two messages in the same direction have the same name.
    pub const fn distinct(names: &[(&str, bool)]) {
        const fn same(a: &[u8], b: &[u8]) -> bool {
            let mut i = 0;
            while i < a.len() && i < b.len() && a[i] == b[i] {
                i += 1;
            }
            i == a.len() && i == b.len()
        }

        let mut i = 0;
        while i < names.len() {
            let mut k = 0;
            while k < i {
                let twice =
                    names[i].1 == names[k].1 && same(names[i].0.as_bytes(), names[k].0.as_bytes());
                assert!(!twice, "two messages have the same name");
                k += 1;
            }
            i += 1;
        }
    }
}

/// Defines messages for both sides. See [`def`](crate::def).
#[macro_export]
macro_rules! messages {
    ($(#[$meta:meta])* $vis:vis $all:ident: $type:ident {
        $($(#[$doc:meta])* $field:ident: $kind:ident<$($arg:ty),+ $(,)?> $(= $name:literal)?),* $(,)?
    }) => {
        $(#[$meta])*
        #[derive(Clone, Copy, Debug)]
        $vis struct $type {
            $($(#[$doc])* pub $field: $crate::def::$kind<$($arg),+>,)*
        }

        $(#[$meta])*
        $vis const $all: $type = $type {
            $($field: $crate::def::$kind::new($crate::messages!(@name $field $($name)?)),)*
        };

        const _: () = $crate::def::__private::distinct(&[$($all.$field.key()),*]);

        impl $crate::def::Messages for $type {
            fn each(&self, f: &mut dyn FnMut($crate::def::Description)) {
                $(f($crate::def::Definition::describe(&self.$field));)*
            }
        }
    };
    (@name $field:ident) => {
        stringify!($field)
    };
    (@name $field:ident $name:literal) => {
        $name
    };
}
