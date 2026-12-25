# How this project follows the Rust rules

The rules are in `.claude/skills/rust-skills`, unchanged from
[leonardomso/rust-skills](https://github.com/leonardomso/rust-skills) 1.7.0. They are written for
all kinds of Rust programs. This library runs on small chips without an operating system, so some
of them do not fit. This page says which, and why.

## Checked by tools

The lint tables of the library, `view` and `demo` turn on `clippy::pedantic` and some lints from
the stricter groups. CI treats every warning as an error. Exceptions in the code
use `#[expect(…, reason = "…")]`, which complains itself once it is no longer needed.

Turned off everywhere:

| Lint | Why |
| --- | --- |
| `cast_precision_loss` | statistics turn counts and times into floats all the time |
| `many_single_char_names`, `similar_names` | formulas are easier to compare with the literature |
| `multiple_crate_versions` | up to the dependencies |
| `unused_async_trait_impl` | an input or output that never has to wait is fine |
| `unknown_lints` | newer versions of Clippy know more lints than older ones |

Unchecked casts and exact comparisons of floats are only allowed in tests, where they are needed
for made up data. `src/lib.rs` turns their lints on.

`view` and `demo` also allow casts from floats to small integers. They draw pictures and simulate
sensors, where a number that is limited to what fits is right.

## Rules that do not fit

| Rules | What we do instead |
| --- | --- |
| `async-tokio-*`, `async-spawn-blocking`, `async-joinset-structured`, `test-tokio-async` | Embassy, and `run_until_stalled` or `surf::sim` with a simulated clock in tests. `surf::port` blocks in threads of its own. |
| `api-types-send`, for futures | The traits do not ask for it, because most riders stay on one Embassy executor. The future of a rider is `Send` if its parts are, and an interrupt executor takes it then. `tests/background.rs` makes sure of that for ours. |
| `mem-*` about the heap, `coll-*` | fixed sizes with `heapless`, except behind the `std` feature |
| `conc-*`, `test-loom-concurrency` | Everything shared is behind an Embassy mutex, except for one flag in `run_until_stalled`. Only `surf::port` has threads, because it runs on computers, and `surf::sim` has one that reports a standstill. They meet riders in one small queue, behind a mutex of `std`. |
| `unsafe-*` | `unsafe_code = "forbid"` |
| `obs-*` | the `defmt` feature, and `Warning` for the data itself |
| `test-mockall-mocking` | Small fakes by hand. Inputs and outputs are injected anyway. |
| `api-impl-rangebounds`, for `Checks::range(low, high)` | `Checks` can be a constant, and that rules out traits |
| `serde-deny-unknown-fields`, `serde-rename-all`, `serde-skip-empty` | `postcard` sends no field names |

## Rules we decided against

- **`err-no-unwrap-prod`, `err-result-over-panic`:** settings that make no sense panic, such as two
  channels with the same name or a range that ends before it starts. It is documented for each
  function, and many are checked by the compiler already. The same goes for `tx` and `rx` of a
  wave without room for another sender or receiver. All of that happens while the program starts,
  and always or never, so you see it the first time it runs. For senders and receivers that come
  and go, there are `try_tx` and `try_rx`. What arrives later, such as damaged bytes, never causes
  a panic.
- **`api-non-exhaustive`:** enums that will grow have it. `Answer`, `Either`, `Overflow`, `Heard`
  and `Readiness` do not, because the compiler should point out every place that ignores a case.
- **`lint-build-warnings`:** CI keeps `RUSTFLAGS="-D warnings"`, since `build.warnings` is ignored
  by older versions of Cargo, and then nothing would be checked.
- **`doc-hidden-setup`, in the README:** its longer examples are not compiled, because GitHub
  would show the hidden lines. Those in the library's own docs are.

## Later

- **`opt-*`, `perf-*`, `test-criterion-bench`:** nothing is tuned before there are measurements on
  a real chip (`perf-profile-first`).
- **`api-newtype-safety`:** the channels of the black box are plain numbers. Shared definitions as
  those of the link would be better.
- **`doc-examples-section`:** modules and the main types have examples, but not every function.
