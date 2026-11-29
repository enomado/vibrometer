/// WiFi подключение и TCP стриминг сэмплов на receiver.
use embassy_futures::yield_now;
use embassy_net::tcp::TcpSocket;
use embassy_net::{
    Runner,
    Stack,
};
use embassy_time::{
    Duration,
    Instant,
    Timer,
};
use esp_println::println;
use esp_radio::wifi::{
    Interface,
    WifiController,
};
use heapless::spsc::Consumer;
use vibro_protocol::{
    Command,
    Frame,
    HEADER_SIZE,
    KpEvent,
    MAX_PACKED_BATCH_SIZE,
};

use crate::capture_control::CaptureJournalItem;
use crate::capture_stream::{
    CapturePackets,
    CapturedSample,
};
use crate::command_rx::{
    CommandFrameError,
    CommandRx,
};
use crate::stream::CMD_QUEUE;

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

/// Забрать доступные команды перед отправкой следующей порции сэмплов.
async fn recv_commands(
    socket: &mut TcpSocket<'_>,
    commands: &mut CommandRx,
    status_subscribed: &mut bool,
    timeline_subscribed: &mut bool,
    boundaries_subscribed: &mut bool,
) {
    // Единственный отправитель CMD_QUEUE. При занятом слоте команды ждут
    // в CommandRx/сокете, пока сеть продолжает отправлять накопленные данные.
    while !CMD_QUEUE.is_full() {
        let Some(frame) = commands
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
        else {
            break;
        };
        match frame {
            Ok(Command::SubscribeCaptureStatus) => *status_subscribed = true,
            Ok(Command::SubscribeCaptureTimeline) => *timeline_subscribed = true,
            Ok(Command::SubscribeCaptureJournalBoundaries) => {
                *timeline_subscribed = true;
                *boundaries_subscribed = true;
            }
            Ok(cmd) => {
                println!("cmd recv: {:?}", cmd);
                CMD_QUEUE
                    .try_send(cmd)
                    .expect("единственный отправитель CMD_QUEUE проверил свободный слот");
                // Даём задаче АЦП начать команду даже при непрерывном потоке.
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
    mut sample_rx: Consumer<'static, CapturedSample>,
    mut kp_rx: Consumer<'static, KpEvent>,
) {
    let mut rx_buffer = [0; 512];
    let mut tx_buffer = [0; 4096];

    stack.wait_link_up().await;
    stack.wait_config_up().await;
    println!("net: link up");

    let remote = (SERVER_IP, SERVER_PORT);
    let mut packets = CapturePackets::new();
    let mut pending_event = None;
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
        let mut status_subscribed = false;
        let mut timeline_subscribed = false;
        let mut boundaries_subscribed = false;
        let mut last_status = None;
        let mut last_boundary_at = None;

        'connected: loop {
            if !socket.may_send() {
                break 'connected;
            }
            let was_subscribed = boundaries_subscribed;
            recv_commands(
                &mut socket,
                &mut commands,
                &mut status_subscribed,
                &mut timeline_subscribed,
                &mut boundaries_subscribed,
            )
            .await;
            if boundaries_subscribed
                && !was_subscribed
                && let Err(e) = send_frame(&mut socket, &Frame::CaptureJournalSubscribed, &mut body_buf).await
            {
                println!("tcp: write error {:?}", e);
                break 'connected;
            }

            if status_subscribed && let Some(status) = crate::isr_capture::capture_status() {
                let now = Instant::now();
                if last_status.is_none_or(|(phase, sent_at)| {
                    phase != status.phase || now - sent_at >= Duration::from_millis(250)
                }) {
                    if let Err(e) =
                        send_frame(&mut socket, &Frame::CaptureStatus(status), &mut body_buf).await
                    {
                        println!("tcp: write error {:?}", e);
                        break 'connected;
                    }
                    last_status = Some((status.phase, now));
                }
            }

            if timeline_subscribed {
                // Ограничиваем порцию журнала, чтобы после паузы TCP
                // следующие команды и очереди данных тоже получили время.
                let boundary_due = boundaries_subscribed
                    && last_boundary_at.is_none_or(|at| Instant::now() - at >= Duration::from_millis(250));
                for _ in 0..8 {
                    let Some(item) = pending_event
                        .map(CaptureJournalItem::Event)
                        .or_else(|| crate::isr_capture::take_capture_journal_item(boundary_due))
                    else {
                        break;
                    };
                    match item {
                        CaptureJournalItem::Event(event) => {
                            if let Err(e) =
                                send_frame(&mut socket, &Frame::CaptureEvent(event), &mut body_buf).await
                            {
                                pending_event = Some(event);
                                println!("tcp: write error {:?}", e);
                                break 'connected;
                            }
                            pending_event = None;
                        }
                        CaptureJournalItem::Boundary(tick) => {
                            if let Err(e) =
                                send_frame(&mut socket, &Frame::CaptureJournalBefore(tick), &mut body_buf)
                                    .await
                            {
                                println!("tcp: write error {:?}", e);
                                break 'connected;
                            }
                            last_boundary_at = Some(Instant::now());
                            break;
                        }
                    }
                }
            }

            // Keyphasor-события — отправляем первыми (они привязаны ко времени).
            while let Some(kp) = kp_rx.dequeue() {
                let frame = Frame::Keyphasor(kp);
                if let Err(e) = send_frame(&mut socket, &frame, &mut body_buf).await {
                    println!("tcp: write error {:?}", e);
                    break 'connected;
                }
            }

            let Some((epoch, packet)) = packets.next_packet(|| sample_rx.dequeue(), &mut packed_samples)
            else {
                Timer::after(Duration::from_millis(10)).await;
                continue;
            };
            let frame = if timeline_subscribed {
                Frame::CaptureData(epoch, packet)
            } else {
                Frame::DataPacked(packet)
            };
            if let Err(e) = send_frame(&mut socket, &frame, &mut body_buf).await {
                println!("tcp: write error {:?}", e);
                break 'connected;
            }
        }

        Timer::after(Duration::from_millis(3000)).await;
    }
}
