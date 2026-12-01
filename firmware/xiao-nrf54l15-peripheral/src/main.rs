#![no_std]
#![no_main]
use defmt_rtt as _;
use embassy_futures::select::{Either3, select3};
use embassy_time::{Duration, Instant, Timer};

use embassy_nrf::bind_interrupts;
use embassy_nrf::gpio::{Input, Level, Output, OutputDrive, Pull};
use yip::DeviceContext;
use yip::YipSession;

use yip::ppi_channels;
use yip::{YipEvent, YipWriter};

use embassy_executor::Spawner;

use yip::peripheral::YipInterruptHandler;

const PERIPHERAL_ID: u8 = 0;
const SEND_INTERVAL: Duration = Duration::from_secs(3);
// Must match the central's configuration.
const CONFIG: yip::Config = yip::Config::new();

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    // GRTC keeps its state across a soft reset. A compare interrupt left
    // enabled by earlier firmware (the factory image uses CC0) is not one the
    // Embassy time driver services, so it would fire forever.
    {
        use embassy_nrf::pac::grtc::regs::Int;
        let grtc = embassy_nrf::pac::GRTC;
        for domain in 0..4 {
            grtc.intenclr(domain).write_value(Int(u32::MAX));
        }
        for channel in 0..12 {
            grtc.events_compare(channel).write_value(0);
        }
    }

    let mut config = embassy_nrf::config::Config::default();
    config.hfclk_source = embassy_nrf::config::HfclkSource::ExternalXtal;
    config.lfclk_source = embassy_nrf::config::LfclkSource::ExternalXtal;
    let p = embassy_nrf::init(config);

    // The antenna switch is unpowered at reset. Power it (P2.03 high) and
    // select the onboard ceramic antenna (P2.05 low), as the Zephyr board does.
    let rf_switch_power = Output::new(p.P2_03, Level::High, OutputDrive::Standard);
    let rf_switch_select = Output::new(p.P2_05, Level::Low, OutputDrive::Standard);
    // Dropping an Output disconnects its pin: keep both driven for good.
    core::mem::forget((rf_switch_power, rf_switch_select));

    bind_interrupts!(
        struct Irqs {
            EGU10 => YipInterruptHandler;
        }
    );

    let device = DeviceContext::new(
        p.RADIO,
        p.TIMER10,
        p.GRTC_CH0,
        ppi_channels![
            p.PPI10_CH0,
            p.PPI10_CH1,
            p.PPI10_CH2,
            p.PPI10_CH3,
            p.PPI10_CH4,
            p.PPI10_CH5,
            p.PPI10_CH6,
            p.PPI10_CH7,
            p.PPI10_CH8,
            p.PPI10_CH9,
            p.PPI10_CH10,
        ],
        ppi_channels![p.PPI20_CH0],
        (p.PPIB21_CH0, p.PPIB11_CH0),
        [
            core::convert::Into::into(p.PPI10_GROUP0),
            core::convert::Into::into(p.PPI10_GROUP1),
            core::convert::Into::into(p.PPI10_GROUP2),
            core::convert::Into::into(p.PPI10_GROUP3),
        ],
        Irqs,
        0,
    );

    let session = yip::peripheral::init(device, PERIPHERAL_ID, CONFIG);

    // USR button and LED, both active-low.
    let button = Input::new(p.P0_00, Pull::Up);
    let led = Output::new(p.P2_00, Level::High, OutputDrive::Standard);

    defmt::info!("XIAO nRF54L15 peripheral {} initialized", PERIPHERAL_ID);

    spawner.spawn(session_task(session, button, led).unwrap());
}

#[embassy_executor::task]
async fn session_task(session: YipSession, mut button: Input<'static>, mut led: Output<'static>) {
    let (rx, mut tx) = session.split();
    let mut stats = CommunicationStats::default();

    yip::peripheral::start();
    let mut next_send = Instant::now() + SEND_INTERVAL;
    let mut next_value = 1u32;
    let mut connected = false;

    loop {
        match select3(button.wait_for_falling_edge(), rx.read(), Timer::at(next_send)).await {
            Either3::First(()) => {
                if connected {
                    stats.send(&mut tx, 0);
                }
            }
            Either3::Second(YipEvent::Connected) => {
                connected = true;
                led.set_low();
                defmt::info!("session connected");
                next_send = Instant::now() + SEND_INTERVAL;
            }
            Either3::Second(YipEvent::Disconnected) => {
                connected = false;
                led.set_high();
                defmt::info!("session disconnected");
            }
            Either3::Second(YipEvent::Packet(packet)) => {
                stats.rx_packets += 1;
                defmt::info!(
                    "rx {} bytes; tx_attempts {} tx_queued {} rx_packets {}",
                    packet.as_slice().len(),
                    stats.tx_attempts,
                    stats.tx_queued,
                    stats.rx_packets
                );
            }
            Either3::Third(()) => {
                next_send = Instant::now() + SEND_INTERVAL;
                if connected {
                    stats.send(&mut tx, next_value);
                    next_value = next_value % 4 + 1;
                }
            }
        }
    }
}

#[derive(Default)]
struct CommunicationStats {
    tx_attempts: u64,
    tx_queued: u64,
    rx_packets: u64,
}

impl CommunicationStats {
    fn send(&mut self, tx: &mut YipWriter, value: u32) {
        let mut arr = [0u8; 200];
        arr[..4].copy_from_slice(&value.to_le_bytes());
        self.tx_attempts += 1;
        if tx.try_write(&arr).is_ok() {
            self.tx_queued += 1;
        } else {
            defmt::warn!("send failed: attempt {} value {}", self.tx_attempts, value);
        }
    }
}

#[panic_handler]
fn panic(info: &core::panic::PanicInfo<'_>) -> ! {
    defmt::error!("panic: {}", defmt::Display2Format(info));
    loop {
        core::hint::spin_loop();
    }
}
