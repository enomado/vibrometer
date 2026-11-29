use vibro_protocol::{
    Command,
    HEADER_SIZE,
};

#[derive(Debug)]
pub(crate) enum CommandFrameError {
    InvalidLength(usize),
    Decode(postcard::Error),
}

pub(crate) struct CommandRx {
    buf:  [u8; 256],
    used: usize,
}

impl CommandRx {
    pub(crate) fn new() -> Self {
        Self {
            buf:  [0; 256],
            used: 0,
        }
    }

    /// Сначала разбирает уже прочитанный кадр. Читает из сокета только при
    /// необходимости, один раз за вызов. Чтение должно вернуть 0, если сокет пуст.
    pub(crate) async fn try_recv_command(
        &mut self,
        read: impl AsyncFnOnce(&mut [u8]) -> usize,
    ) -> Option<Result<Command, CommandFrameError>> {
        if let Some(frame) = self.take_frame() {
            return Some(frame);
        }

        self.used += read(&mut self.buf[self.used..]).await;
        self.take_frame()
    }

    fn take_frame(&mut self) -> Option<Result<Command, CommandFrameError>> {
        if self.used < HEADER_SIZE {
            return None;
        }

        let payload_len = u32::from_be_bytes(self.buf[..HEADER_SIZE].try_into().unwrap()) as usize;
        if payload_len == 0 || payload_len > self.buf.len() - HEADER_SIZE {
            self.used = 0;
            return Some(Err(CommandFrameError::InvalidLength(payload_len)));
        }

        let frame_len = HEADER_SIZE + payload_len;
        if self.used < frame_len {
            return None;
        }

        let command =
            postcard::from_bytes(&self.buf[HEADER_SIZE..frame_len]).map_err(CommandFrameError::Decode);
        // Длина известна даже при ошибке декодирования, поэтому хвост сохраняем.
        self.buf.copy_within(frame_len..self.used, 0);
        self.used -= frame_len;
        Some(command)
    }
}
