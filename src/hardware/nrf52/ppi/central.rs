use embassy_nrf::pac;

use super::{Channels, PpiChannel, PpiGroup, YIP_PPI_CHANNEL_COUNT};
use crate::hardware::api::CentralPpi;
use crate::hardware::clock::Nrf52CentralClock;
use crate::hardware::egu::{Nrf52Egu, Trigger};

pub(crate) struct Nrf52CentralPpi {
    channels: Channels,
    group: PpiGroup<'static>,
    // One-shot RX completion: the address deadline and CRCOK.
    completion_group: PpiGroup<'static>,
    // RX-phase group: the address deadline and its ADDRESS disarm.
    rx_group: PpiGroup<'static>,
    // Channels armed only through groups, never by `enable()`.
    completion_mask: u32,
}

impl Nrf52CentralPpi {
    pub(crate) fn new(
        channels: [PpiChannel<'static>; YIP_PPI_CHANNEL_COUNT],
        [group, completion_group, rx_group]: [PpiGroup<'static>; 3],
    ) -> Self {
        let mut this = Self {
            channels: Channels::new(channels),
            group,
            completion_group,
            rx_group,
            completion_mask: 0,
        };
        this.clear_all();
        this
    }

    fn include_group(&mut self, channel: usize) {
        pac::PPI.chg(self.group.number()).modify(|w| {
            w.set_ch(self.channels.number(channel), true);
        })
    }

    fn clear_all(&mut self) {
        self.clear();
        self.channels.clear_endpoints();
    }
}

impl Drop for Nrf52CentralPpi {
    fn drop(&mut self) {
        self.clear_all();
    }
}

impl CentralPpi for Nrf52CentralPpi {
    type Clock = Nrf52CentralClock;
    type Egu = Nrf52Egu;

    fn clear(&mut self) {
        self.disable();
        for group in [&self.group, &self.completion_group, &self.rx_group] {
            pac::PPI.chg(group.number()).write(|_| ());
        }
        self.completion_mask = 0;
    }

    fn enable(&mut self) {
        // Completion stays disarmed until the scheduled TX actually starts.
        self.channels.enable(self.channels.all & !self.completion_mask);
    }

    fn disable(&mut self) {
        self.channels.disable();
    }

    fn configure_central(&mut self, clock: &mut Nrf52CentralClock, _egu: &mut Nrf52Egu) {
        self.clear_all();
        let ppi = pac::PPI;
        let radio = pac::RADIO;
        let timer = clock.timer.regs();
        let egu = _egu.regs();

        let timeslot_end = Trigger::TimeslotEnd.number();

        let group_num = self.group.number();
        let task_group_enable = ppi.tasks_chg(group_num).en();
        let task_group_disable = ppi.tasks_chg(group_num).dis();
        let completion_num = self.completion_group.number();
        let completion_enable = ppi.tasks_chg(completion_num).en();
        let completion_disable = ppi.tasks_chg(completion_num).dis();
        let rx_num = self.rx_group.number();
        self.completion_mask = (1u32 << self.channels.number(2))
            | (1u32 << self.channels.number(3))
            | (1u32 << self.channels.number(9));
        ppi.chg(completion_num).write(|w| {
            w.set_ch(self.channels.number(2), true);
            w.set_ch(self.channels.number(3), true);
        });
        // The deadline (2) also belongs to the RX group, so a received ADDRESS
        // can disarm it without touching CRCOK (3) in the completion group.
        ppi.chg(rx_num).write(|w| {
            w.set_ch(self.channels.number(2), true);
            w.set_ch(self.channels.number(9), true);
        });

        // timer.comp0 -> radio.txen, group.en
        self.channels.connect(
            0,
            timer.events_compare(0),
            radio.tasks_txen(),
            Some(task_group_enable),
        );
        self.include_group(0);

        // radio.disabled -> (radio.rxen, group.dis)
        self.channels.connect(
            1,
            radio.events_disabled(),
            radio.tasks_rxen(),
            Some(task_group_disable),
        );
        self.include_group(1);

        // First completion disarms both CRCOK and timeout before ISR dispatch.
        self.channels.connect(
            2,
            timer.events_compare(1),
            egu.tasks_trigger(timeslot_end),
            Some(completion_disable),
        );

        self.channels.connect(
            3,
            radio.events_crcok(),
            egu.tasks_trigger(timeslot_end),
            Some(completion_disable),
        );

        // egu.triggered0 -> (radio.disable)
        self.channels.connect(
            4,
            egu.events_triggered(timeslot_end),
            radio.tasks_disable(),
            None,
        );

        // configure_central()
        self.channels.connect(5, radio.events_end(), timer.tasks_capture(2), None);
        self.include_group(5);

        // A PPI channel has one fork; use a spare channel for the second group.
        self.channels.connect(6, timer.events_compare(0), completion_enable, None);

        // CC1 is an address deadline. ADDRESS also fires during our own TX, so
        // the disarm channel is armed only once the radio is in RX: RXREADY
        // enables the RX group; ADDRESS then disables the deadline (and itself).
        // The radio always ends a matched packet with CRCOK or CRCERROR.
        self.channels.connect(
            8,
            radio.events_rxready(),
            ppi.tasks_chg(rx_num).en(),
            None,
        );
        self.channels.connect(
            9,
            radio.events_address(),
            ppi.tasks_chg(rx_num).dis(),
            None,
        );
        self.channels.connect(
            10,
            radio.events_crcerror(),
            egu.tasks_trigger(timeslot_end),
            Some(completion_disable),
        );

        // Unlike the TX-only END capture, keep ADDRESS capture active through RX.
        // Scheduling uses CC3 only after these channels have been disabled.
        #[cfg(feature = "ack-diagnostics")]
        self.channels.connect(7, radio.events_address(), timer.tasks_capture(3), None);
    }
}
