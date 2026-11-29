/// WiFi подключение и TCP стриминг сэмплов на receiver.
use core::sync::atomic::Ordering;

use embassy_futures::yield_now;
use embassy_net::tcp::TcpSocket;
use embassy_net::{
    Runner,
    Stack,
};
use embassy_time::{
    Duration,
    Timer,
};
use esp_println::println;
use esp_radio::wifi::{
    Interface,
    WifiController,
};
use heapless::spsc::Consumer;
use vibro_protocol::packing::pack_samples_ch0;
use vibro_protocol::{
    Frame,
    HEADER_SIZE,
    KpEvent,
    MAX_BATCH_SIZE,
    MAX_PACKED_BATCH_SIZE,
    PackedPacket,
    Sample,
};
use vibro_types::{
    PacketSeq,
    SampleRateHz,
};

use crate::command_rx::{
    CommandFrameError,
    CommandRx,
};
use crate::stream::{
    CMD_QUEUE,
    CURRENT_PGA,
    CURRENT_SAMPLE_RATE,
    RECONFIG_IN_PROGRESS,
};

include!(concat!(env!("OUT_DIR"), "/constants.rs"));

#[embassy_executor::task]
pub async fn connection(mut controller: WifiController<'static>) {
    loop {
        println!("wifi: connecting...");
        match controller.connect_async().await {
            Ok(info) => {
                println!("wifi: connected {:?}", info);
                let info = controller.wait_for_disconnect_async().await.ok();
                println!("wifi: disconnected {:?}", info);
            }
            Err(e) => {
                println!("wifi: error {:?}", e);
            }
        }
        Timer::after(Duration::from_millis(5000)).await;
    }
}

#[embassy_executor::task]
// esp-radio: `Interface` больше не параметризован лайфтаймом.
pub async fn net_task(mut runner: Runner<'static, Interface>) {
    runner.run().await;
}

/// Забрать из очереди до MAX_BATCH_SIZE сэмплов (lock-free).
fn drain_samples(rx: &mut Consumer<'static, Sample>, buf: &mut heapless::Vec<Sample, MAX_BATCH_SIZE>) {
    while !buf.is_full() {
        if let Some(s) = rx.dequeue() {
            buf.push(s).unwrap();
        } else {
            break;
        }
    }
}

/// Забрать доступные команды перед отправкой следующей порции сэмплов.
async fn recv_commands(socket: &mut TcpSocket<'_>, commands: &mut CommandRx) {
    while let Some(frame) = commands
        .try_recv_command(async |free| {
            // В сокете может лежать только часть кадра. Читаем доступный
            // кусок, чтобы стриминг продолжался и без остатка команды.
            if !socket.can_recv() {
                return 0;
            }
            socket
                .read_with(|chunk| {
                    let n = chunk.len().min(free.len());
                    free[..n].copy_from_slice(&chunk[..n]);
                    (n, n)
                })
                .await
                .unwrap_or(0)
        })
        .await
    {
        match frame {
            Ok(cmd) => {
                println!("cmd recv: {:?}", cmd);
                CMD_QUEUE.send(cmd).await;
                // Даём задаче АЦП выполнить команду перед отправкой данных.
                yield_now().await;
            }
            Err(CommandFrameError::InvalidLength(len)) => println!("cmd recv: invalid payload_len={}", len),
            Err(CommandFrameError::Decode(err)) => println!("cmd recv: postcard decode failed: {:?}", err),
        }
    }
}

async fn write_all(socket: &mut TcpSocket<'_>, mut data: &[u8]) -> Result<(), embassy_net::tcp::Error> {
    while !data.is_empty() {
        let written = socket.write(data).await?;
        if written == 0 {
            return Err(embassy_net::tcp::Error::ConnectionReset);
        }
        data = &data[written..];
    }
    Ok(())
}

/// Сериализовать Frame в body_buf (с 4-байтным заголовком длины) и отправить.
/// Возвращает Err при ошибке TCP.
async fn send_frame(
    socket: &mut TcpSocket<'_>,
    frame: &Frame<'_>,
    body_buf: &mut [u8; 4096],
) -> Result<(), embassy_net::tcp::Error> {
    let payload = postcard::to_slice(frame, &mut body_buf[HEADER_SIZE..]).unwrap();
    let payload_len = payload.len();
    body_buf[..HEADER_SIZE].copy_from_slice(&(payload_len as u32).to_be_bytes());
    write_all(socket, &body_buf[..HEADER_SIZE + payload_len]).await
}

#[embassy_executor::task]
pub async fn stream_loop(
    stack: Stack<'static>,
    mut sample_rx: Consumer<'static, Sample>,
    mut kp_rx: Consumer<'static, KpEvent>,
) {
    let mut rx_buffer = [0; 512];
    let mut tx_buffer = [0; 4096];

    stack.wait_link_up().await;
    stack.wait_config_up().await;
    println!("net: link up");

    let remote = (SERVER_IP, SERVER_PORT);
    let mut seq: u32 = 0;
    loop {
        let mut socket = TcpSocket::new(stack, &mut rx_buffer, &mut tx_buffer);
        socket.set_timeout(Some(Duration::from_secs(30)));

        println!("tcp: connecting to {}:{}", SERVER_IP, SERVER_PORT);
        if let Err(e) = socket.connect(remote).await {
            println!("tcp: connect error {:?}", e);
            Timer::after(Duration::from_millis(3000)).await;
            continue;
        }
        println!("tcp: connected");

        let mut commands = CommandRx::new();
        let mut body_buf = [0u8; 4096];
        let mut packed_samples = [0; MAX_PACKED_BATCH_SIZE];

        'connected: loop {
            recv_commands(&mut socket, &mut commands).await;

            // Keyphasor-события — отправляем первыми (они привязаны ко времени).
            while let Some(kp) = kp_rx.dequeue() {
                let frame = Frame::Keyphasor(kp);
                if let Err(e) = send_frame(&mut socket, &frame, &mut body_buf).await {
                    println!("tcp: write error {:?}", e);
                    break 'connected;
                }
            }

            // ADC-сэмплы.
            let mut samples = heapless::Vec::<Sample, MAX_BATCH_SIZE>::new();
            drain_samples(&mut sample_rx, &mut samples);

            // Пока reconfig — выбрасываем сэмплы: они накопились до take_peripherals
            // и содержат данные со старым rate/PGA. ISR возобновится после give_back,
            // флаг будет снят, и следующие сэмплы уже будут с новыми настройками.
            //
            // ВАЖНО: обязательно yield (.await) перед continue — иначе embassy не может
            // переключиться на adc_command_task, и получается дедлок: stream_loop крутится
            // без .await, не давая выполниться задаче reconfig, которая должна снять флаг.
            if RECONFIG_IN_PROGRESS.load(Ordering::Acquire) {
                Timer::after(Duration::from_millis(1)).await;
                continue;
            }

            if samples.is_empty() {
                Timer::after(Duration::from_millis(10)).await;
                continue;
            }

            // Все части уже снятого батча относятся к одним настройкам АЦП.
            let sample_rate = SampleRateHz(CURRENT_SAMPLE_RATE.load(Ordering::Relaxed));
            let pga = CURRENT_PGA.load(Ordering::Relaxed);
            let mut remaining = samples.as_slice();
            while let Some((base_tick, packed, rest)) = pack_samples_ch0(remaining, &mut packed_samples) {
                seq = seq.wrapping_add(1);
                let frame = Frame::DataPacked(PackedPacket {
                    seq: PacketSeq(seq),
                    sample_rate,
                    pga,
                    base_tick,
                    samples: packed,
                });
                if let Err(e) = send_frame(&mut socket, &frame, &mut body_buf).await {
                    println!("tcp: write error {:?}", e);
                    break 'connected;
                }
                remaining = rest;
            }
        }

        Timer::after(Duration::from_millis(3000)).await;
    }
}
