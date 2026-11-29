use vibro_protocol::Command;
#[cfg(feature = "alloc")]
use vibro_protocol::{
    CaptureEpoch,
    Frame,
    FrameOwned,
    KpEvent,
    PackedPacket,
    Packet,
    Sample,
};
use vibro_types::SampleRateHz;
#[cfg(feature = "alloc")]
use vibro_types::{
    AdcCount,
    PacketSeq,
};

// Фиксированные payload'ы Postcard 1.1.3. Проверяем байты в обе стороны,
// поскольку round-trip сам по себе не ловит несовместимое изменение формата.
#[test]
fn commands() {
    let mut buf = [0; 16];
    let set_pga = [0, 8];
    let set_rate = [1, 0xD0, 0x0F];

    assert_eq!(
        postcard::to_slice(&Command::SetPga(8), &mut buf).unwrap(),
        &set_pga
    );
    assert_eq!(
        postcard::to_slice(&Command::SetDataRate(SampleRateHz(2000)), &mut buf).unwrap(),
        &set_rate
    );
    assert!(matches!(
        postcard::from_bytes(&set_pga).unwrap(),
        Command::SetPga(8)
    ));
    assert!(matches!(
        postcard::from_bytes(&set_rate).unwrap(),
        Command::SetDataRate(SampleRateHz(2000))
    ));
    assert_eq!(
        postcard::to_slice(&Command::SubscribeCaptureStatus, &mut buf).unwrap(),
        [2]
    );
    assert_eq!(postcard::to_slice(&Command::RetryCapture, &mut buf).unwrap(), [3]);
    assert_eq!(
        postcard::to_slice(&Command::SubscribeCaptureTimeline, &mut buf).unwrap(),
        [4]
    );
    assert_eq!(
        postcard::to_slice(&Command::SubscribeCaptureJournalBoundaries, &mut buf).unwrap(),
        [5]
    );
}

#[cfg(feature = "alloc")]
#[test]
fn data_frame() {
    let mut buf = [0; 16];
    let payload = [0, 7, 0xD0, 0x0F, 8, 1, 0x81, 1, 6, 3, 0x80, 1];
    let frame = Frame::Data(Packet {
        seq:         PacketSeq(7),
        sample_rate: SampleRateHz(2000),
        pga:         8,
        samples:     &[Sample {
            ch0:   AdcCount(-65),
            ch1:   AdcCount(3),
            flags: 3,
            tick:  128,
        }],
    });

    assert_eq!(postcard::to_slice(&frame, &mut buf).unwrap(), &payload);
    let FrameOwned::Data(packet) = postcard::from_bytes(&payload).unwrap() else {
        panic!("ожидался кадр Data");
    };
    assert_eq!(packet.seq, PacketSeq(7));
    assert_eq!(packet.sample_rate, SampleRateHz(2000));
    assert_eq!(packet.pga, 8);
    assert!(matches!(
        packet.samples.as_slice(),
        [Sample {
            ch0:   AdcCount(-65),
            ch1:   AdcCount(3),
            flags: 3,
            tick:  128,
        }]
    ));
}

#[cfg(feature = "alloc")]
#[test]
fn packed_data_frame() {
    let mut buf = [0; 32];
    let sample = [0xFF, 0xFF, 0xBF, 3, 0, 0];
    let payload = [1, 7, 0xD0, 0x0F, 8, 0x80, 1, 6, 0xFF, 0xFF, 0xBF, 3, 0, 0];
    let packet = PackedPacket {
        seq:         PacketSeq(7),
        sample_rate: SampleRateHz(2000),
        pga:         8,
        base_tick:   128,
        samples:     &sample,
    };
    let tracked = Frame::CaptureData(CaptureEpoch(258), packet.clone());
    let frame = Frame::DataPacked(packet);

    assert_eq!(postcard::to_slice(&frame, &mut buf).unwrap(), &payload);
    let FrameOwned::DataPacked(packet) = postcard::from_bytes(&payload).unwrap() else {
        panic!("ожидался кадр DataPacked");
    };
    assert_eq!(packet.seq, PacketSeq(7));
    assert_eq!(packet.sample_rate, SampleRateHz(2000));
    assert_eq!(packet.pga, 8);
    assert_eq!(packet.base_tick, 128);
    assert_eq!(packet.samples.as_slice(), sample);

    let extended_payload = [&[5, 0x82, 2], &payload[1..]].concat();
    assert_eq!(postcard::to_slice(&tracked, &mut buf).unwrap(), extended_payload);
    let FrameOwned::CaptureData(epoch, packet) = postcard::from_bytes(&extended_payload).unwrap() else {
        panic!("ожидался кадр CaptureData");
    };
    assert_eq!(epoch, CaptureEpoch(258));
    assert_eq!(packet.samples.as_slice(), sample);
}

#[cfg(feature = "alloc")]
#[test]
fn keyphasor_frame() {
    let mut buf = [0; 16];
    let payload = [2, 0x80, 1];
    let frame = Frame::Keyphasor(KpEvent { tick: 128 });

    assert_eq!(postcard::to_slice(&frame, &mut buf).unwrap(), &payload);
    assert!(matches!(
        postcard::from_bytes(&payload).unwrap(),
        FrameOwned::Keyphasor(KpEvent { tick: 128 })
    ));
}

#[cfg(feature = "alloc")]
#[test]
fn journal_subscription_and_boundary_frames() {
    let mut buf = [0; 16];
    assert_eq!(
        postcard::to_slice(&Frame::CaptureJournalBefore(128), &mut buf).unwrap(),
        [6, 0x80, 1]
    );
    assert!(matches!(
        postcard::from_bytes(&[6, 0x80, 1]).unwrap(),
        FrameOwned::CaptureJournalBefore(128)
    ));
    assert_eq!(
        postcard::to_slice(&Frame::CaptureJournalSubscribed, &mut buf).unwrap(),
        [7]
    );
    assert!(matches!(
        postcard::from_bytes(&[7]).unwrap(),
        FrameOwned::CaptureJournalSubscribed
    ));
}
