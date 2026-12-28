use embassy_nrf::pac;

use super::{
    CENTRAL_PPI_CHANNEL_COUNT, CentralFixedPpi, Channels, FIXED_RADIO_END_CAPTURE2,
    FIXED_TIMER_COMPARE0_TXEN, PpiChannel, PpiGroup,
};
use crate::hardware::api::CentralPpi;
use crate::hardware::clock::Nrf52CentralClock;
use crate::hardware::egu::{Nrf52Egu, Trigger};

// Configurable routes. TX start and the TX END capture use the pre-programmed
// channels 20 and 27.
const TX_TO_RX: usize = 0;
const RX_DEADLINE: usize = 1;
const RX_CRCOK: usize = 2;
const SLOT_END: usize = 3;
const RX_ARM: usize = 4;
const RX_ADDRESS: usize = 5;
const RX_CRCERROR: usize = 6;
#[cfg(feature = "ack-diagnostics")]
const ADDRESS_CAPTURE: usize = 7;

pub(crate) struct Nrf52CentralPpi {
    channels: Channels<CENTRAL_PPI_CHANNEL_COUNT>,
    // TX-phase group: TX start, the TX-to-RX turnaround and the END capture.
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
        channels: [PpiChannel<'static>; CENTRAL_PPI_CHANNEL_COUNT],
        _fixed: CentralFixedPpi,
        [group, completion_group, rx_group]: [PpiGroup<'static>; 3],
    ) -> Self {
        let mut this = Self {
            channels: Channels::new(
                channels,
                &[FIXED_TIMER_COMPARE0_TXEN, FIXED_RADIO_END_CAPTURE2],
            ),
            group,
            completion_group,
            rx_group,
            completion_mask: 0,
        };
        this.clear_all();
        this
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
        self.channels
            .enable(self.channels.all & !self.completion_mask);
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
        let completion_num = self.completion_group.number();
        let completion_enable = ppi.tasks_chg(completion_num).en();
        let completion_disable = ppi.tasks_chg(completion_num).dis();
        let rx_num = self.rx_group.number();

        self.completion_mask = self.channels.mask(&[RX_DEADLINE, RX_CRCOK, RX_ADDRESS]);
        // `enable()` arms these each slot; the turnaround disarms them so the
        // DISABLED that ends RX cannot start another RX.
        ppi.chg(group_num).write(|w| {
            w.set_ch(FIXED_TIMER_COMPARE0_TXEN, true);
            w.set_ch(FIXED_RADIO_END_CAPTURE2, true);
            w.set_ch(self.channels.number(TX_TO_RX), true);
        });
        ppi.chg(completion_num).write(|w| {
            w.set_ch(self.channels.number(RX_DEADLINE), true);
            w.set_ch(self.channels.number(RX_CRCOK), true);
        });
        // The deadline also belongs to the RX group, so a received ADDRESS can
        // disarm it without touching CRCOK in the completion group.
        ppi.chg(rx_num).write(|w| {
            w.set_ch(self.channels.number(RX_DEADLINE), true);
            w.set_ch(self.channels.number(RX_ADDRESS), true);
        });

        // Fixed 20: timer.comp0 -> (radio.txen, completion.en). Completion
        // stays disarmed until the scheduled TX actually starts.
        self.channels
            .fork_fixed(FIXED_TIMER_COMPARE0_TXEN, Some(completion_enable));

        // Fixed 27: radio.end -> timer.cap2, TX only.
        self.channels.fork_fixed(FIXED_RADIO_END_CAPTURE2, None);

        // radio.disabled -> (radio.rxen, group.dis)
        self.channels.connect(
            TX_TO_RX,
            radio.events_disabled(),
            radio.tasks_rxen(),
            Some(ppi.tasks_chg(group_num).dis()),
        );

        // First completion disarms both CRCOK and timeout before ISR dispatch.
        self.channels.connect(
            RX_DEADLINE,
            timer.events_compare(1),
            egu.tasks_trigger(timeslot_end),
            Some(completion_disable),
        );

        self.channels.connect(
            RX_CRCOK,
            radio.events_crcok(),
            egu.tasks_trigger(timeslot_end),
            Some(completion_disable),
        );

        // egu.triggered0 -> (radio.disable)
        self.channels.connect(
            SLOT_END,
            egu.events_triggered(timeslot_end),
            radio.tasks_disable(),
            None,
        );

        // CC1 is an address deadline. ADDRESS also fires during our own TX, so
        // the disarm channel is armed only once the radio is in RX: RXREADY
        // enables the RX group; ADDRESS then disables the deadline (and itself).
        // The radio always ends a matched packet with CRCOK or CRCERROR.
        self.channels.connect(
            RX_ARM,
            radio.events_rxready(),
            ppi.tasks_chg(rx_num).en(),
            None,
        );
        self.channels.connect(
            RX_ADDRESS,
            radio.events_address(),
            ppi.tasks_chg(rx_num).dis(),
            None,
        );
        self.channels.connect(
            RX_CRCERROR,
            radio.events_crcerror(),
            egu.tasks_trigger(timeslot_end),
            Some(completion_disable),
        );

        // Unlike the TX-only END capture, keep ADDRESS capture active through RX.
        // Scheduling uses CC3 only after these channels have been disabled.
        #[cfg(feature = "ack-diagnostics")]
        self.channels.connect(
            ADDRESS_CAPTURE,
            radio.events_address(),
            timer.tasks_capture(3),
            None,
        );
    }
}
