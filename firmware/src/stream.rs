use core::sync::atomic::Ordering;

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_time::{
    Duration,
    Timer,
};
use esp_hal::timer::systimer::SystemTimer;
use heapless::spsc::{
    Consumer,
    Producer,
    Queue,
};
use libm::sinf;
use static_cell::StaticCell;
use vibro_protocol::{
    Command,
    KpEvent,
};
use vibro_types::{
    AdcCount,
    SampleRateHz,
};

use crate::ads1256_settings::{
    Ads1256Settings,
    Reconfiguration,
};
use crate::capture_stream::{
    CaptureConfig,
    CaptureState,
    CapturedSample,
};

/// Размер lock-free SPSC очереди сэмплов.
/// 4096 сэмплов ≈ 546 мс при 7500 SPS, 2 сек при 2000 SPS.
/// Буфер выдерживает краткие задержки Wi-Fi/TCP (~96 КиБ RAM).
pub const SAMPLE_QUE_SIZE: usize = 4096;

/// Размер SPSC очереди keyphasor-событий.
/// Keyphasor — 1 раз за оборот: при 200 Гц (12000 RPM) = 200 событий/сек.
/// 32 слота — запас на ~160 мс при максимальных оборотах.
pub const KP_QUE_SIZE: usize = 32;

/// Lock-free SPSC очередь: DRDY ISR → stream_loop.
static SAMPLE_QUE: StaticCell<Queue<CapturedSample, SAMPLE_QUE_SIZE>> = StaticCell::new();

/// Lock-free SPSC очередь: keyphasor ISR → stream_loop.
static KP_QUE: StaticCell<Queue<KpEvent, KP_QUE_SIZE>> = StaticCell::new();

/// FIFO от network к adc_command_task. При заполнении следующие команды
/// остаются в TCP-буфере до освобождения слота.
pub(crate) static CMD_QUEUE: Channel<CriticalSectionRawMutex, Command, 1> = Channel::new();

/// Инициализировать SPSC очереди и вернуть (sample_producer, sample_consumer, kp_producer, kp_consumer).
/// Вызывать один раз из main перед spawn задач.
pub fn init_queues() -> (
    Producer<'static, CapturedSample>,
    Consumer<'static, CapturedSample>,
    Producer<'static, KpEvent>,
    Consumer<'static, KpEvent>,
) {
    let sample_q = SAMPLE_QUE.init(Queue::new());
    let (sp, sc) = sample_q.split();
    let kp_q = KP_QUE.init(Queue::new());
    let (kp, kc) = kp_q.split();
    (sp, sc, kp, kc)
}

/// Заглушка: генерирует реалистичный виброметрический сигнал вместо реального ADC.
///
/// Моделирует:
///   ch0 = A1 * sin(2π * f_rot * t + φ0)    — 1x (дисбаланс), датчик X
///
/// Параметры:
///   f_rot = 50 Гц (3000 RPM) — частота вращения
///   fs = 2000 Гц — частота дискретизации
///   A1 = 1_000_000 LSB (~12% от 24-бит диапазона) — амплитуда 1x
///   Keyphasor каждые fs/f_rot = 40 сэмплов (1 раз за оборот).
///
/// ADS1256 24-бит: диапазон ±8_388_607. Типичный сигнал виброметра — тысячи LSB.
#[embassy_executor::task]
pub async fn adc_loop_stub(
    mut sample_tx: Producer<'static, CapturedSample>,
    mut kp_tx: Producer<'static, KpEvent>,
) {
    // Период одного сэмпла: 500 мкс = 2 кГц
    const PERIOD_US: u64 = 500;

    // Частота вращения: 50 Гц (3000 RPM)
    const F_ROT_HZ: f32 = 50.0;
    // Частота дискретизации: 2 кГц
    const FS_HZ: f32 = 2000.0;
    // Амплитуда 1x: ~12% от 24-бит диапазона
    const AMP_1X: f32 = 1_000_000.0;
    const CONFIG: CaptureConfig = CaptureConfig::new(Ads1256Settings {
        rate: SampleRateHz(FS_HZ as u16),
        pga:  1,
    });

    // Угловой шаг за один сэмпл: 2π * f_rot / fs
    const OMEGA_STEP: f32 = 2.0 * core::f32::consts::PI * F_ROT_HZ / FS_HZ;

    // Keyphasor каждые fs/f_rot сэмплов = 40 сэмплов
    const KP_PERIOD: u32 = (FS_HZ / F_ROT_HZ) as u32; // 40

    let mut angle: f32 = 0.0;
    let mut count: u32 = 0;

    loop {
        let _ = CMD_QUEUE.try_receive();

        let ch0 = (AMP_1X * sinf(angle)) as i32;

        // Keyphasor-событие — отдельный фрейм с точным timestamp.
        if count % KP_PERIOD == 0 {
            let tick = SystemTimer::unit_value(esp_hal::timer::systimer::Unit::Unit0);
            let _ = kp_tx.enqueue(KpEvent { tick });
        }

        let tick = SystemTimer::unit_value(esp_hal::timer::systimer::Unit::Unit0);
        let _ = sample_tx.enqueue(CONFIG.sample(tick, AdcCount(ch0), 0));

        angle += OMEGA_STEP;
        if angle >= 2.0 * core::f32::consts::PI {
            angle -= 2.0 * core::f32::consts::PI;
        }
        count = count.wrapping_add(1);

        Timer::after(Duration::from_micros(PERIOD_US)).await;
    }
}

/// Диагностика ISR: печатает ISR calls/sec и drop count каждую секунду.
#[embassy_executor::task]
pub async fn isr_stats_task() {
    loop {
        Timer::after(Duration::from_secs(1)).await;
        let count = crate::isr_capture::ISR_COUNT.load(Ordering::Relaxed);
        crate::isr_capture::ISR_COUNT.store(0, Ordering::Relaxed);
        let drops = crate::isr_capture::ISR_DROP_COUNT.load(Ordering::Relaxed);
        crate::isr_capture::ISR_DROP_COUNT.store(0, Ordering::Relaxed);
        let kp_count = crate::isr_capture::KP_COUNT.load(Ordering::Relaxed);
        crate::isr_capture::KP_COUNT.store(0, Ordering::Relaxed);
        let kp_drops = crate::isr_capture::KP_DROP_COUNT.load(Ordering::Relaxed);
        crate::isr_capture::KP_DROP_COUNT.store(0, Ordering::Relaxed);
        esp_println::println!(
            "ISR: {}/s  drops: {}  KP: {}/s  kp_drops: {}",
            count,
            drops,
            kp_count,
            kp_drops
        );
    }
}

/// Задача обработки команд (SetPga, SetDataRate).
/// Берёт следующую команду из очереди, забирает периферию из ISR, выполняет команду, возвращает.
/// Сам захват семплов — в ISR (isr_capture), эта задача только для reconfig.
#[embassy_executor::task]
pub async fn adc_command_task() {
    let mut configs = CaptureState::new(CaptureConfig::STARTUP);
    loop {
        let cmd = CMD_QUEUE.receive().await;
        let requested = match configs.plan(cmd) {
            Reconfiguration::Unsupported => {
                esp_println::println!("ADS1256: unsupported command {:?}", cmd);
                continue;
            }
            Reconfiguration::Unchanged => continue,
            Reconfiguration::Apply(settings) => settings,
        };

        let mut capture = crate::isr_capture::take_adc();
        let verified = capture.adc.configure(requested).await;
        let config = configs.complete(requested, verified);
        if let Err(err) = &config {
            esp_println::println!("ADS1256: capture paused after {:?}: {:?}", cmd, err);
        }
        crate::isr_capture::give_back(capture, config.ok());
    }
}
