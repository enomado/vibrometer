//! Звуковые уведомления при старте/стопе записи.
//! WAV-файлы из assets/ (CC0, bigsoundbank.com).
//!
//! Аудиовыход открывается при запуске с флагом `--sound` и переиспользуется.

use std::io::Cursor;
use std::sync::OnceLock;

use rodio::stream::MixerDeviceSink;
use rodio::{
    Decoder,
    DeviceSinkBuilder,
};

/// Встроенные WAV-файлы (include_bytes компилирует в бинарник).
static START_WAV: &[u8] = include_bytes!("../assets/rec_start.wav");
static STOP_WAV: &[u8] = include_bytes!("../assets/rec_stop.wav");

static SINK: OnceLock<MixerDeviceSink> = OnceLock::new();

/// Открыть аудиовыход один раз при явном включении звука.
pub fn init() {
    match DeviceSinkBuilder::open_default_sink() {
        Ok(mut sink) => {
            sink.log_on_drop(false);
            SINK.set(sink).ok().expect("аудиовыход уже открыт");
        }
        Err(error) => eprintln!("Звуковые уведомления недоступны ({error})"),
    }
}

pub fn is_enabled() -> bool {
    SINK.get().is_some()
}

/// Проиграть встроенный WAV через глобальный mixer.
fn play_wav(data: &'static [u8]) {
    let Some(sink) = SINK.get() else { return };
    let cursor = Cursor::new(data);
    let source = Decoder::new(cursor).unwrap();
    sink.mixer().add(source);
}

/// Звук начала записи.
pub fn beep_rec_start() {
    play_wav(START_WAV);
}

/// Звук конца записи.
pub fn beep_rec_stop() {
    play_wav(STOP_WAV);
}
