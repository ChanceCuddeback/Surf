/// Spawns a rider as its own Embassy task.
///
/// Embassy tasks cannot be generic and riders are nothing but generics. This
/// macro writes the concrete task for you, so you never have to spell out the
/// rider's type.
///
/// ```no_run
/// # use embassy_time::Duration;
/// # use surf::{
/// #     Pass, Rider, Sample, launch, ops::RollingMean, time::{Sampler, Sensor},
/// #     wave::{Broadcast, Overflow},
/// # };
/// # type Wave = Broadcast<Sample<f32>, 16, 1>;
/// # static RAW: Wave = Wave::new(Overflow::DropOldest);
/// # static AVG: Wave = Wave::new(Overflow::DropOldest);
/// # struct MyAdc;
/// # impl Sensor for MyAdc {
/// #     type Value = f32;
/// #     async fn read(&mut self) -> f32 { 0.0 }
/// # }
/// # fn start(spawner: embassy_executor::Spawner) {
/// launch!(spawner, filter = Rider::new(
///     RAW.rx(),
///     RollingMean::<f32, 8>::new(),
///     AVG.tx(),
/// ));
/// # }
/// ```
///
/// The rider is built inside the task, so it can use statics but not local
/// variables. List the locals to move in, such as peripherals, with their types:
///
/// ```no_run
/// # use embassy_time::Duration;
/// # use surf::{
/// #     Pass, Rider, Sample, launch, ops::RollingMean, time::{Sampler, Sensor},
/// #     wave::{Broadcast, Overflow},
/// # };
/// # type Wave = Broadcast<Sample<f32>, 16, 1>;
/// # static RAW: Wave = Wave::new(Overflow::DropOldest);
/// # static AVG: Wave = Wave::new(Overflow::DropOldest);
/// # struct MyAdc;
/// # impl Sensor for MyAdc {
/// #     type Value = f32;
/// #     async fn read(&mut self) -> f32 { 0.0 }
/// # }
/// # fn start(spawner: embassy_executor::Spawner, adc: MyAdc) {
/// launch!(spawner, acquire[adc: MyAdc] = Rider::new(
///     Sampler::every(Duration::from_millis(10), adc),
///     Pass,
///     RAW.tx(),
/// ));
/// # }
/// ```
///
/// It also takes a rider that is [guarded](crate::Rider::guarded_by).
///
/// The spawner can also be a `SendSpawner`, for an executor that runs in an interrupt. Then all parts of the
/// rider have to be `Send`. See [`background`](crate::background#where-to-run-what) for when that helps.
///
/// Your firmware needs `embassy-executor` 0.10 as a direct dependency. Each
/// `launch!` can run once: a second pass through the same line panics, because
/// the task's storage is static.
#[macro_export]
macro_rules! launch {
    ($spawner:expr, $name:ident $([$($arg:ident : $ty:ty),* $(,)?])? = $rider:expr $(,)?) => {{
        #[::embassy_executor::task]
        async fn $name($($($arg: $ty),*)?) {
            $rider.run().await;
        }
        $spawner.spawn($name($($($arg),*)?).expect("this rider was already launched"));
    }};
}
