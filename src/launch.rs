/// Spawns a rider as its own Embassy task.
///
/// Embassy tasks cannot be generic and riders are nothing but generics. This
/// macro writes the concrete task for you, so you never have to spell out the
/// rider's type.
///
/// ```ignore
/// launch!(spawner, filter = Rider::new(
///     RAW.rx().unwrap(),
///     RollingMean::<f32, 8>::new(),
///     AVG.tx(Overflow::DropOldest).unwrap(),
/// ));
/// ```
///
/// The rider is built inside the task, so it can use statics but not local
/// variables. List the locals to move in, such as peripherals, with their types:
///
/// ```ignore
/// launch!(spawner, acquire[adc: MyAdc] = Rider::new(
///     Sampler::every(Duration::from_millis(10), adc),
///     Pass,
///     RAW.tx(Overflow::DropOldest).unwrap(),
/// ));
/// ```
///
/// It also takes a rider that is [guarded](crate::Rider::guarded_by).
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
