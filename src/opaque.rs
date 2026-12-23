/// Implements `Debug` for types whose insides cannot be printed, such as locks and riders.
///
/// They show their name, and the fields that are listed.
macro_rules! opaque {
    ($(#[$cfg:meta])* [$($generics:tt)*] $type:ty as $name:literal $(, $field:ident)*) => {
        $(#[$cfg])*
        impl<$($generics)*> ::core::fmt::Debug for $type {
            fn fmt(&self, f: &mut ::core::fmt::Formatter<'_>) -> ::core::fmt::Result {
                f.debug_struct($name)
                    $(.field(stringify!($field), &self.$field))*
                    .finish_non_exhaustive()
            }
        }
    };
}

pub(crate) use opaque;
