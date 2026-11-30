use crate::link::LinkState;
use crate::linkedlist::Received;
use crate::packet::{PacketHandle, RxReceiver, TxSender, YipSessionEndpoints};

pub struct YipSession {
    reader: YipReader,
    writer: YipWriter,
}

impl YipSession {
    pub fn new(endpoints: YipSessionEndpoints) -> Self {
        Self {
            reader: YipReader {
                receiver: endpoints.rx,
            },
            writer: YipWriter {
                sender: endpoints.tx,
            },
        }
    }

    pub fn split(self) -> (YipReader, YipWriter) {
        (self.reader, self.writer)
    }
}

/// What a session receives, in link order.
///
/// Connection events alternate: every `Connected` after the first is preceded
/// by a `Disconnected`, even if the link dropped and recovered before the app
/// read either. Packets not read before a disconnect are discarded, so every
/// `Packet` belongs to the most recent `Connected`.
pub enum YipEvent {
    Connected,
    Disconnected,
    Packet(PacketHandle),
}

pub struct YipReader {
    receiver: RxReceiver,
}

impl YipReader {
    pub async fn read(&self) -> YipEvent {
        match self.receiver.receive_any().await {
            Received::Event(LinkState::Connected(_)) => YipEvent::Connected,
            Received::Event(LinkState::Disconnected) => YipEvent::Disconnected,
            Received::Item(packet) => YipEvent::Packet(PacketHandle(packet)),
        }
    }
}

pub struct YipWriter {
    sender: TxSender,
}

impl YipWriter {
    pub fn try_write(&mut self, data: &[u8]) -> Result<(), ()> {
        let mut packet = self.sender.try_acquire().ok_or(())?;

        packet.set(data)?;
        self.sender.send(packet);

        crate::trigger_start();
        Ok(())
    }

    pub async fn write(&mut self, data: &[u8]) -> Result<(), ()> {
        let mut packet = self.sender.acquire().await.map_err(|_| ())?;

        packet.set(data)?;
        self.sender.send(packet);

        crate::trigger_start();
        Ok(())
    }
}
