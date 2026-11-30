#![no_std]
#![no_main]
use defmt_rtt as _;
use embassy_futures::select::{Either, select};

use embassy_nrf::bind_interrupts;
use embassy_nrf::config::{Config, HfclkSource, LfclkSource};
use embassy_nrf::gpio::{Input, Pull};

use embassy_sync::channel::Channel;
use yip::DeviceContext;
use yip::YipSession;

use yip::ppi_channels;
use yip::YipEvent;

use embassy_executor::Spawner;

use yip::central::YipInterruptHandler;
const LINKS: usize = 2;

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let mut config = Config::default();
    config.clock_speed = embassy_nrf::config::ClockSpeed::CK128;
    config.hfclk_source = HfclkSource::ExternalXtal;
    config.lfclk_source = LfclkSource::ExternalXtal;

    let p = embassy_nrf::init(config);

    // Random per boot so Sync epochs differ across central reboots.
    let seed = embassy_nrf::crypto::rng::Rng::new_blocking(p.CRYPTO_RNG).blocking_next_u32();
    defmt::info!("YIP seed {=u32:#010x}", seed);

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
        seed,
    );

    let sessions = yip::central::init::<LINKS>(device);

    // nRF54 DK button pins, active-low with pull-ups.
    let b1 = Input::new(p.P1_26, Pull::Up);
    let b2 = Input::new(p.P1_09, Pull::Up);
    let b3 = Input::new(p.P1_08, Pull::Up);
    let b4 = Input::new(p.P0_05, Pull::Up);

    spawner.spawn(gpio_task(b1, b2, b3, b4).unwrap());

    defmt::info!("nRF54 central initialized: {} links", LINKS);

    for (id, session) in sessions.into_iter().enumerate() {
        spawner.spawn(session_task(session, id).unwrap());
    }

    yip::central::start();
}

#[embassy_executor::task(pool_size = LINKS)]
async fn session_task(session: YipSession, id: usize) {
    defmt::info!("session {} start", id);
    let (rx, mut tx) = session.split();
    let mut connected = false;

    loop {
        // Button presses wait in COUNTS until the link is connected.
        let buttons = connected && id == 0;
        let button = async move {
            if buttons {
                COUNTS.receive().await
            } else {
                core::future::pending().await
            }
        };

        match select(button, rx.read()).await {
            Either::First(pressed) => {
                let mut arr: [u8; 200] = [0; 200];
                let bytes = pressed.to_le_bytes();
                arr[..bytes.len()].copy_from_slice(&bytes);

                let _ = tx.try_write(arr.as_slice());
            }
            Either::Second(YipEvent::Connected) => {
                connected = true;
                defmt::info!("id {} connected", id);
            }
            Either::Second(YipEvent::Disconnected) => {
                connected = false;
                defmt::info!("id {} disconnected", id);
            }
            Either::Second(YipEvent::Packet(packet)) => {
                let data = packet.as_slice();
                let value = data
                    .get(..4)
                    .map(|b| u32::from_le_bytes(b.try_into().unwrap()));
                defmt::info!("id {} rx {} bytes value {}", id, data.len(), value);
            }
        }
    }
}

use embassy_futures::select::{Either4, select4};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;

pub static COUNTS: Channel<CriticalSectionRawMutex, u32, 16> = Channel::new();

#[embassy_executor::task]
async fn gpio_task(
    mut b1: Input<'static>,
    mut b2: Input<'static>,
    mut b3: Input<'static>,
    mut b4: Input<'static>,
) {
    loop {
        let id = match select4(
            b1.wait_for_low(),
            b2.wait_for_low(),
            b3.wait_for_low(),
            b4.wait_for_low(),
        )
        .await
        {
            Either4::First(_) => 1,
            Either4::Second(_) => 2,
            Either4::Third(_) => 3,
            Either4::Fourth(_) => 4,
        };

        defmt::info!("버튼 {} 눌림", id);
        // 여기서 Channel로 id 전달 가능
        if COUNTS.try_send(id).is_err() {
            defmt::debug!("send {} failed!", id);
        }

        // 누르고 있는 동안 반복 처리되지 않도록 해제 대기
        match id {
            1 => b1.wait_for_high().await,
            2 => b2.wait_for_high().await,
            3 => b3.wait_for_high().await,
            4 => b4.wait_for_high().await,
            _ => unreachable!(),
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
