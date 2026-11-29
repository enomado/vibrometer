use clap::ValueEnum;
use vibro_receiver::order_tracking::Channel;

#[derive(Clone, Copy, ValueEnum)]
pub(super) enum ChannelArg {
    Ch0,
    Ch1,
}

impl From<ChannelArg> for Channel {
    fn from(channel: ChannelArg) -> Self {
        match channel {
            ChannelArg::Ch0 => Self::Ch0,
            ChannelArg::Ch1 => Self::Ch1,
        }
    }
}
