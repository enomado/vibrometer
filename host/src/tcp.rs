use std::io::{
    Read,
    Write,
};
use std::net::{
    TcpListener,
    TcpStream,
};
use std::ops::RangeInclusive;
use std::sync::{
    Arc,
    Mutex,
};
use std::time::Instant;

use eframe::egui;
use vibro_protocol::{
    CaptureEpoch,
    CaptureEvent,
    Command,
    FrameOwned,
    HEADER_SIZE,
    MAX_BATCH_SIZE,
    PACKED_CH0_SAMPLE_SIZE,
    PackedPacketOwned,
    Sample,
};
use vibro_receiver::recording_file::{
    ReceivedFrameGap,
    ReceivedPeriod,
    RecordingCapture,
};
use vibro_types::{
    AdcCount,
    PacketSeq,
    SampleRateHz,
};

use crate::recording::{
    AUTO_REC_IDLE_TIMEOUT,
    ConnStatus,
    LIVE_BUF_SIZE,
    Shared,
    finish_disconnected_recording,
    finish_recording,
    flush_ready_recordings,
    process_keyphasor,
    process_recording_sample,
};

/// Максимальный допустимый payload (байт).
/// postcard varint: Sample ≈ 12 байт макс, + seq(5) + sample_rate(3) + vec_len(3) → ~1200+11.
/// Берём с запасом.
const MAX_PAYLOAD: usize = MAX_BATCH_SIZE * 3 * size_of::<Sample>() + 64;
const DIAG_PERIOD: std::time::Duration = std::time::Duration::from_secs(1);
const REPAINT_PERIOD: std::time::Duration = std::time::Duration::from_millis(33);

/// Журнал и диапазоны полученных сэмплов относятся к одному TCP-сеансу.
/// Порядок получения журнала и пакетов независим, для сопоставления служат
/// эпохи и абсолютные тики. В журнале возможны периоды без сэмплов.
#[derive(Default)]
pub(crate) struct CaptureTimeline {
    pub(crate) events: Vec<CaptureEvent>,
    pub(crate) periods: Vec<ReceivedPeriod>,
    pub(crate) journal_subscribed: bool,
    frame_gaps: Vec<ReceivedFrameGap>,
    pending_missing_frames: u64,
    first_boundary: Option<u64>,
    last_boundary: Option<u64>,
}

impl CaptureTimeline {
    fn note_samples(
        &mut self,
        epoch: Option<CaptureEpoch>,
        sample_rate: SampleRateHz,
        pga: u8,
        ticks: RangeInclusive<u64>,
    ) {
        let missing_frames = std::mem::take(&mut self.pending_missing_frames);
        if missing_frames > 0
            && let Some(previous) = self.periods.last()
        {
            self.frame_gaps.push(ReceivedFrameGap {
                missing_frames,
                before_tick: *previous.ticks.end(),
                after_tick: *ticks.start(),
            });
        }
        if let Some(last) = self.periods.last_mut()
            && (last.epoch, last.sample_rate, last.pga) == (epoch, sample_rate, pga)
        {
            last.ticks = *last.ticks.start()..=*ticks.end();
        } else {
            self.periods.push(ReceivedPeriod {
                epoch,
                sample_rate,
                pga,
                ticks,
            });
        }
    }

    fn note_boundary(&mut self, tick: u64) {
        self.first_boundary.get_or_insert(tick);
        self.last_boundary = Some(tick);
    }

    pub(crate) fn journal_covers_end(&self, last_tick: u64) -> bool {
        self.last_boundary.is_some_and(|tick| tick > last_tick)
    }

    pub(crate) fn recording_window(
        &self,
        ticks: RangeInclusive<u64>,
        ended_by_disconnect: bool,
    ) -> RecordingCapture {
        let periods = self
            .periods
            .iter()
            .filter_map(|period| {
                let first = (*ticks.start()).max(*period.ticks.start());
                let last = (*ticks.end()).min(*period.ticks.end());
                (first <= last).then(|| {
                    ReceivedPeriod {
                        ticks: first..=last,
                        ..period.clone()
                    }
                })
            })
            .collect();

        let mut preceding_transition = None;
        let mut events = Vec::new();
        for &event in &self.events {
            let (first, last) = match event {
                CaptureEvent::Transition { tick, .. } => {
                    if tick < *ticks.start() {
                        preceding_transition = Some(event);
                    }
                    (tick, tick)
                }
                CaptureEvent::Loss(loss) => (loss.first_tick, loss.last_tick),
                CaptureEvent::JournalGap(gap) => {
                    if gap.first_tick < *ticks.start() && gap.omitted_transitions > 0 {
                        // Между переходом и началом записи могла измениться фаза захвата.
                        preceding_transition = None;
                    }
                    (gap.first_tick, gap.last_tick)
                }
            };
            if first <= *ticks.end() && last >= *ticks.start() {
                events.push(event);
            }
        }
        if let Some(event) = preceding_transition {
            events.insert(0, event);
        }
        RecordingCapture {
            periods,
            events,
            frame_gaps: Some(
                self.frame_gaps
                    .iter()
                    .filter(|gap| ticks.contains(&gap.before_tick) && ticks.contains(&gap.after_tick))
                    .cloned()
                    .collect(),
            ),
            journal_coverage: self
                .first_boundary
                .zip(self.last_boundary)
                .map(|(first, last)| first..last),
            ended_by_disconnect,
        }
    }
}

struct SessionDiag {
    started_at:      Instant,
    last_print_at:   Instant,
    last_repaint_at: Instant,
    packets:         u64,
    samples:         u64,
    keyphasors:      u64,
    expected_seq:    Option<u32>,
    seq_gaps:        u64,
}

impl SessionDiag {
    fn new(now: Instant) -> Self {
        Self {
            started_at:      now,
            last_print_at:   now,
            last_repaint_at: now,
            packets:         0,
            samples:         0,
            keyphasors:      0,
            expected_seq:    None,
            seq_gaps:        0,
        }
    }

    fn note_packet(&mut self, seq: PacketSeq, sample_count: usize) -> u32 {
        let seq = seq.as_u32();
        // Первый кадр задаёт начало отсчёта в этом TCP-сеансе.
        let expected = self.expected_seq.replace(seq.wrapping_add(1)).unwrap_or(seq);
        let gap = seq.wrapping_sub(expected);
        if gap > 0 {
            self.seq_gaps += u64::from(gap);
            println!("WARNING: seq gap! expected={expected} got={seq} (lost {gap} packets)");
        }
        self.packets += 1;
        self.samples += sample_count as u64;
        gap
    }

    fn note_keyphasor(&mut self) {
        self.keyphasors += 1;
    }

    fn maybe_print(&mut self, peer: &str) {
        let now = Instant::now();
        let dt = now.duration_since(self.last_print_at);
        if dt < DIAG_PERIOD {
            return;
        }

        let dt_s = dt.as_secs_f64().max(1e-6);
        let uptime_s = now.duration_since(self.started_at).as_secs_f64();
        println!(
            "tcp {peer}: {:.1}s uptime | {:.1} pkt/s | {:.0} samp/s | {:.1} kp/s | seq_gaps={}",
            uptime_s,
            self.packets as f64 / dt_s,
            self.samples as f64 / dt_s,
            self.keyphasors as f64 / dt_s,
            self.seq_gaps,
        );

        self.last_print_at = now;
        self.packets = 0;
        self.samples = 0;
        self.keyphasors = 0;
    }

    fn maybe_repaint(&mut self, ctx: &egui::Context) {
        let now = Instant::now();
        if now.duration_since(self.last_repaint_at) >= REPAINT_PERIOD {
            ctx.request_repaint();
            self.last_repaint_at = now;
        }
    }
}

fn read_frame(stream: &mut TcpStream, recv_buf: &mut Vec<u8>) -> anyhow::Result<FrameOwned> {
    let mut len_buf = [0u8; HEADER_SIZE];
    stream.read_exact(&mut len_buf)?;
    let payload_len = u32::from_be_bytes(len_buf) as usize;

    // Защита от рассинхронизации фрейминга: если payload_len явно мусор,
    // не аллоцируем гигабайт, а сразу обрываем соединение.
    if payload_len > MAX_PAYLOAD {
        anyhow::bail!("payload_len={payload_len} exceeds MAX_PAYLOAD={MAX_PAYLOAD}, framing lost");
    }

    recv_buf.resize(payload_len, 0);
    stream.read_exact(&mut recv_buf[..payload_len])?;

    let frame: FrameOwned = postcard::from_bytes(&recv_buf[..payload_len])?;
    Ok(frame)
}

/// Отправить команду firmware через TCP.
/// Framing: [4 байта BE длина] + postcard payload — тот же формат что и Packet.
fn send_command(stream: &mut TcpStream, cmd: Command) -> anyhow::Result<()> {
    let mut body_buf = [0u8; 64];
    let payload = postcard::to_slice(&cmd, &mut body_buf[HEADER_SIZE..])?;
    let payload_len = payload.len();
    body_buf[..HEADER_SIZE].copy_from_slice(&(payload_len as u32).to_be_bytes());
    stream.write_all(&body_buf[..HEADER_SIZE + payload_len])?;
    Ok(())
}

fn decode_i24_be(bytes: &[u8]) -> i32 {
    let raw = ((bytes[0] as u32) << 16) | ((bytes[1] as u32) << 8) | (bytes[2] as u32);
    if raw & 0x800000 != 0 {
        (raw | 0xFF00_0000) as i32
    } else {
        raw as i32
    }
}

fn unpack_samples_ch0(mut tick: u64, packed: &[u8]) -> impl ExactSizeIterator<Item = Sample> {
    packed.chunks_exact(PACKED_CH0_SAMPLE_SIZE).map(move |chunk| {
        let dt = u16::from_be_bytes([chunk[4], chunk[5]]);
        tick = tick.wrapping_add(u64::from(dt));
        Sample {
            ch0: AdcCount(decode_i24_be(&chunk[..3])),
            ch1: AdcCount::ZERO,
            flags: chunk[3],
            tick,
        }
    })
}

pub(super) fn receive_samples(
    sh: &mut Shared,
    rate: SampleRateHz,
    pga: u8,
    seq: PacketSeq,
    epoch: Option<CaptureEpoch>,
    missing_frames: u32,
    samples: impl ExactSizeIterator<Item = Sample>,
) {
    if sh.sample_rate != rate && sh.sample_rate != SampleRateHz::ZERO {
        sh.live_buf.clear();
    }
    sh.sample_rate = rate;
    sh.pga = pga;
    sh.note_stream_packet(rate);
    sh.retry_stuck_rate_change(rate, Instant::now());
    sh.last_seq = seq;
    sh.last_packet_at = Some(Instant::now());
    sh.total_samples += samples.len() as u64;
    // Если кадр пуст, правая граница появится с первым следующим сэмплом.
    sh.capture_timeline.pending_missing_frames += u64::from(missing_frames);

    let mut samples = samples.peekable();
    let first_tick = samples.peek().map(|sample| sample.tick);
    let mut last_tick = None;
    for sample in samples {
        last_tick = Some(sample.tick);
        if sh.live_buf.len() >= LIVE_BUF_SIZE {
            sh.live_buf.pop_front();
        }
        sh.live_buf.push_back(sample);
        process_recording_sample(sh, sample);
    }
    if let (Some(first), Some(last)) = (first_tick, last_tick) {
        sh.capture_timeline.note_samples(epoch, rate, pga, first..=last);
    }

    if sh.recording
        && sh
            .auto_rec_last_kp_at
            .is_some_and(|t| t.elapsed() > AUTO_REC_IDLE_TIMEOUT)
    {
        finish_recording(sh);
    }
}

fn receive_packed(
    sh: &mut Shared,
    diag: &mut SessionDiag,
    pkt: PackedPacketOwned,
    epoch: Option<CaptureEpoch>,
) -> anyhow::Result<()> {
    anyhow::ensure!(
        pkt.samples.len() % PACKED_CH0_SAMPLE_SIZE == 0,
        "invalid packed payload len={}",
        pkt.samples.len()
    );
    let samples = unpack_samples_ch0(pkt.base_tick, &pkt.samples);
    let missing_frames = diag.note_packet(pkt.seq, samples.len());
    receive_samples(
        sh,
        pkt.sample_rate,
        pkt.pga,
        pkt.seq,
        epoch,
        missing_frames,
        samples,
    );
    Ok(())
}

fn receive_session(
    stream: &mut TcpStream,
    shared: &Mutex<Shared>,
    ctx: &egui::Context,
    peer: &str,
) -> anyhow::Result<()> {
    let result = receive_frames(stream, shared, ctx, peer);
    finish_disconnected_recording(&mut shared.lock().unwrap());
    result
}

fn receive_frames(
    stream: &mut TcpStream,
    shared: &Mutex<Shared>,
    ctx: &egui::Context,
    peer: &str,
) -> anyhow::Result<()> {
    // Без FIN обрыв Wi-Fi иначе обнаружится только после TCP retransmit timeout.
    stream.set_read_timeout(Some(std::time::Duration::from_secs(5)))?;
    stream.set_write_timeout(Some(std::time::Duration::from_secs(5)))?;
    stream.set_nodelay(true)?;

    let (pga, rate) = {
        let mut sh = shared.lock().unwrap();
        sh.status = ConnStatus::Connected(peer.to_owned());
        sh.capture_status = None;
        sh.capture_timeline = CaptureTimeline::default();
        sh.kp_ticks.clear();
        sh.live_buf.clear();
        sh.last_keyphasor_at = None;
        sh.last_packet_at = None;
        (sh.desired_pga, sh.desired_rate)
    };
    ctx.request_repaint();

    send_command(stream, Command::SubscribeCaptureStatus)?;
    send_command(stream, Command::SubscribeCaptureTimeline)?;
    send_command(stream, Command::SubscribeCaptureJournalBoundaries)?;
    send_command(stream, Command::SetPga(pga))?;
    if rate != SampleRateHz::ZERO {
        send_command(stream, Command::SetDataRate(rate))?;
    }
    println!("tcp: sent initial config pga={pga} rate={rate:?}");

    let mut recv_buf = Vec::with_capacity(MAX_PAYLOAD);
    let mut diag = SessionDiag::new(Instant::now());
    loop {
        let frame = read_frame(stream, &mut recv_buf)?;
        let cmds = {
            let mut sh = shared.lock().unwrap();
            match frame {
                FrameOwned::Data(pkt) => {
                    let missing_frames = diag.note_packet(pkt.seq, pkt.samples.len());
                    receive_samples(
                        &mut sh,
                        pkt.sample_rate,
                        pkt.pga,
                        pkt.seq,
                        None,
                        missing_frames,
                        pkt.samples.into_iter(),
                    );
                }
                FrameOwned::DataPacked(pkt) => {
                    receive_packed(&mut sh, &mut diag, pkt, None)?;
                }
                FrameOwned::CaptureData(epoch, pkt) => {
                    receive_packed(&mut sh, &mut diag, pkt, Some(epoch))?;
                }
                FrameOwned::Keyphasor(kp) => {
                    diag.note_keyphasor();
                    sh.keyphasor_count += 1;
                    sh.last_keyphasor_at = Some(Instant::now());
                    sh.kp_ticks.push(kp.tick);
                    if sh.recording {
                        sh.rec_kp_ticks.push(kp.tick);
                    }
                    process_keyphasor(&mut sh);
                }
                FrameOwned::CaptureStatus(status) => sh.note_capture_status(status),
                FrameOwned::CaptureEvent(event) => sh.capture_timeline.events.push(event),
                FrameOwned::CaptureJournalBefore(tick) => sh.capture_timeline.note_boundary(tick),
                FrameOwned::CaptureJournalSubscribed => sh.capture_timeline.journal_subscribed = true,
            }
            flush_ready_recordings(&mut sh);
            // Статус АЦП приходит и при пустых очередях данных и keyphasor.
            std::mem::take(&mut sh.cmd_queue)
        };

        // На сокете в обе стороны работает один поток, без mutex на I/O.
        for cmd in cmds {
            shared.lock().unwrap().mark_command_sent(cmd);
            send_command(stream, cmd)?;
            println!("cmd sent: {cmd:?}");
        }

        diag.maybe_print(peer);
        diag.maybe_repaint(ctx);
    }
}

pub(crate) fn tcp_listener_thread(shared: Arc<Mutex<Shared>>, ctx: egui::Context) {
    let addr = "0.0.0.0:7100";
    let listener = TcpListener::bind(addr).unwrap();
    println!("listening on {addr}");

    loop {
        shared.lock().unwrap().status = ConnStatus::Listening;
        ctx.request_repaint();

        let (mut stream, peer) = match listener.accept() {
            Ok(v) => v,
            Err(e) => {
                shared.lock().unwrap().status = ConnStatus::Disconnected(format!("accept error: {e}"));
                ctx.request_repaint();
                continue;
            }
        };

        let peer = peer.to_string();
        println!("connected: {peer}");
        if let Err(e) = receive_session(&mut stream, &shared, &ctx, &peer) {
            println!("disconnect ({peer}): {e}");
            let mut sh = shared.lock().unwrap();
            sh.clear_pending_commands();
            sh.capture_status = None;
            sh.status = ConnStatus::Disconnected(format!("{peer}: {e}"));
            ctx.request_repaint();
        }
    }
}

#[cfg(test)]
#[path = "tcp_capture_test.rs"]
mod capture_tests;

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use vibro_protocol::packing::pack_samples_ch0;
    use vibro_protocol::{
        CaptureFault,
        CaptureLosses,
        CapturePhase,
        CaptureStatus,
        Frame,
        KpEvent,
        MAX_PACKED_BATCH_SIZE,
        PackedPacket,
    };

    use super::*;

    pub(super) fn read_command(firmware: &mut TcpStream) -> Command {
        let mut len = [0; HEADER_SIZE];
        firmware.read_exact(&mut len).unwrap();
        let mut body = vec![0; u32::from_be_bytes(len) as usize];
        firmware.read_exact(&mut body).unwrap();
        postcard::from_bytes(&body).unwrap()
    }

    pub(super) fn send_frame(firmware: &mut TcpStream, frame: Frame<'_>) {
        let mut bytes = [0; 4096];
        let len = postcard::to_slice(&frame, &mut bytes[HEADER_SIZE..])
            .unwrap()
            .len();
        bytes[..HEADER_SIZE].copy_from_slice(&(len as u32).to_be_bytes());
        firmware.write_all(&bytes[..HEADER_SIZE + len]).unwrap();
    }

    fn assert_packed_tcp_frames(sample_rate: SampleRateHz, ticks: &[u64], frame_counts: &[usize]) -> Vec<u8> {
        let samples: Vec<_> = ticks
            .iter()
            .enumerate()
            .map(|(index, &tick)| {
                Sample {
                    ch0: AdcCount(if index % 2 == 0 { -0x80_0000 } else { 0x7F_FFFF }),
                    ch1: AdcCount::ZERO,
                    flags: (index % 4) as u8,
                    tick,
                }
            })
            .collect();
        let listener = TcpListener::bind(("127.0.0.1", 0)).unwrap();
        let mut sender = TcpStream::connect(listener.local_addr().unwrap()).unwrap();
        let (mut receiver, _) = listener.accept().unwrap();
        receiver.set_read_timeout(Some(Duration::from_secs(2))).unwrap();

        let mut remaining = samples.as_slice();
        let mut packed_buf = [0; MAX_PACKED_BATCH_SIZE];
        let mut frame_buf = [0; 4096];
        let mut recv_buf = Vec::new();
        let mut wire = Vec::new();
        for (index, &count) in frame_counts.iter().enumerate() {
            let (base_tick, packed, rest) = pack_samples_ch0(remaining, &mut packed_buf).unwrap();
            let seq = PacketSeq(index as u32 + 1);
            let frame = Frame::DataPacked(PackedPacket {
                seq,
                sample_rate,
                pga: 8,
                base_tick,
                samples: packed,
            });
            let payload_len = postcard::to_slice(&frame, &mut frame_buf[HEADER_SIZE..])
                .unwrap()
                .len();
            frame_buf[..HEADER_SIZE].copy_from_slice(&(payload_len as u32).to_be_bytes());
            let bytes = &frame_buf[..HEADER_SIZE + payload_len];
            sender.write_all(bytes).unwrap();
            wire.extend_from_slice(bytes);

            let FrameOwned::DataPacked(packet) = read_frame(&mut receiver, &mut recv_buf).unwrap() else {
                panic!("ожидался кадр DataPacked");
            };
            assert_eq!(packet.seq, seq);
            assert_eq!(packet.sample_rate, sample_rate);
            assert_eq!(packet.pga, 8);
            assert_eq!(packet.base_tick, remaining[0].tick);
            assert_eq!(packet.samples.len(), count * PACKED_CH0_SAMPLE_SIZE);
            for (actual, expected) in
                unpack_samples_ch0(packet.base_tick, &packet.samples).zip(&remaining[..count])
            {
                assert_eq!(actual.tick, expected.tick);
                assert_eq!(actual.ch0, expected.ch0);
                assert_eq!(actual.ch1, expected.ch1);
                assert_eq!(actual.flags, expected.flags);
            }
            remaining = rest;
        }
        assert!(remaining.is_empty());
        wire
    }

    #[test]
    fn packed_tcp_preserves_long_sample_intervals() {
        let base_tick = u64::from(u32::MAX) + 1;
        assert_packed_tcp_frames(SampleRateHz(100), &[base_tick, base_tick + 160_000], &[1, 1]);

        let at_limit = base_tick + 65_535;
        let after_gap = at_limit + 65_536;
        assert_packed_tcp_frames(
            SampleRateHz(2000),
            &[base_tick, at_limit, after_gap, after_gap + 8_000],
            &[2, 2],
        );
    }

    #[test]
    fn packed_tcp_keeps_2khz_wire_format() {
        let base_tick = u64::from(u32::MAX) + 1;
        let wire = assert_packed_tcp_frames(SampleRateHz(2000), &[base_tick, base_tick + 8_000], &[2]);
        assert_eq!(
            wire,
            [
                0, 0, 0, 23, // Длина Postcard payload
                1, 1, 0xD0, 0x0F, 8, 0x80, 0x80, 0x80, 0x80, 0x10, 12, // Заголовок DataPacked
                0x80, 0, 0, 0, 0, 0, // Первый сэмпл, dt = 0
                0x7F, 0xFF, 0xFF, 1, 0x1F, 0x40, // Второй сэмпл, dt = 8000
            ]
        );
    }

    #[test]
    fn sends_retry_on_the_same_socket_while_adc_is_stopped() {
        let listener = TcpListener::bind(("127.0.0.1", 0)).unwrap();
        let mut firmware = TcpStream::connect(listener.local_addr().unwrap()).unwrap();
        firmware.set_read_timeout(Some(Duration::from_secs(2))).unwrap();
        let (mut stream, _) = listener.accept().unwrap();
        let shared = Mutex::new(Shared::new());
        let status = CaptureStatus {
            phase:          CapturePhase::Stopped(CaptureFault::DrdyTimeout),
            since_tick:     1_000_000,
            reset_attempts: 2,
            losses:         CaptureLosses {
                sample_queue: 3,
                keyphasor_queue: 1,
                drdy_timeouts: 3,
                ..CaptureLosses::default()
            },
        };

        std::thread::scope(|scope| {
            let session =
                scope.spawn(|| receive_session(&mut stream, &shared, &egui::Context::default(), "test"));
            assert!(matches!(
                read_command(&mut firmware),
                Command::SubscribeCaptureStatus
            ));
            assert!(matches!(
                read_command(&mut firmware),
                Command::SubscribeCaptureTimeline
            ));
            assert!(matches!(
                read_command(&mut firmware),
                Command::SubscribeCaptureJournalBoundaries
            ));
            assert!(matches!(read_command(&mut firmware), Command::SetPga(1)));

            {
                let mut sh = shared.lock().unwrap();
                sh.mark_command_sent(Command::SetDataRate(SampleRateHz(2000)));
                sh.enqueue_command(Command::RetryCapture);
            }
            // До команды нет ни сэмплов, ни меток оборота. Очередь отправляет статусный кадр.
            send_frame(&mut firmware, Frame::CaptureStatus(status));
            assert!(matches!(read_command(&mut firmware), Command::RetryCapture));
            {
                let sh = shared.lock().unwrap();
                assert_eq!(sh.capture_status, Some(status));
                assert!(sh.pending_rate.is_none());
                assert!(sh.live_buf.is_empty());
                assert_eq!(sh.keyphasor_count, 0);
            }

            let resumed = CaptureStatus {
                phase: CapturePhase::Running,
                since_tick: 2_032_000,
                reset_attempts: 3,
                ..status
            };
            send_frame(&mut firmware, Frame::Keyphasor(KpEvent { tick: 2_000_000 }));
            send_frame(&mut firmware, Frame::CaptureStatus(resumed));
            send_frame(
                &mut firmware,
                Frame::DataPacked(PackedPacket {
                    seq:         PacketSeq(1),
                    sample_rate: SampleRateHz(500),
                    pga:         1,
                    base_tick:   resumed.since_tick,
                    samples:     &[0, 0, 17, 0, 0, 0],
                }),
            );
            drop(firmware);
            assert!(session.join().unwrap().is_err()); // EOF после всех кадров.
            let sh = shared.lock().unwrap();
            assert_eq!(sh.capture_status, Some(resumed));
            assert_eq!(sh.kp_ticks, [2_000_000]);
            assert_eq!(sh.live_buf[0].tick, 2_032_000);
            assert_eq!(sh.live_buf[0].ch0, AdcCount(17));
            assert_eq!(
                sh.capture_timeline.periods,
                [ReceivedPeriod {
                    epoch:       None,
                    sample_rate: SampleRateHz(500),
                    pga:         1,
                    ticks:       2_032_000..=2_032_000,
                }]
            );
            assert!(sh.capture_timeline.events.is_empty());
        });
    }
}
