#![no_std]
#![no_main]
use defmt_rtt as _;
use embassy_futures::select::{Either, select};

use embassy_nrf::gpio::{self, Input, Pull};
use embassy_nrf::mode::Async;
use embassy_nrf::{bind_interrupts, peripherals};
use embassy_sync::channel::Channel;
use yip::YipSession;

use yip::YipEvent;
use yip::ppi_channels;

use embassy_executor::Spawner;

use yip::central::YipInterruptHandler;
const LINKS: usize = 2;

// use yip::peripheral::YipInterruptHandler;
// use yip::peripheral::YipPeripheral as Role;
// const LINKS: usize = 1;

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = embassy_nrf::init(Default::default());

    let seed = embassy_nrf::rng::Rng::new_blocking(p.RNG).blocking_next_u32();

    let clock = embassy_nrf::pac::CLOCK;

    clock.events_hfclkstarted().write_value(0);
    clock.tasks_hfclkstart().write_value(1);

    while clock.events_hfclkstarted().read() == 0 {}
    defmt::debug!("HFCLK is startted");

    bind_interrupts!(
        struct Irqs {
            EGU2_SWI2 => YipInterruptHandler;
            GPIOTE => gpio::InterruptHandler<peripherals::P0_11>,
                gpio::InterruptHandler<peripherals::P0_12>,
                gpio::InterruptHandler<peripherals::P0_24>,
                gpio::InterruptHandler<peripherals::P0_25>;
        }
    );

    // The pre-programmed channels 20 and 27 are wired to TIMER0.
    #[cfg(not(feature = "ack-diagnostics"))]
    let channels = ppi_channels![
        p.PPI_CH0, p.PPI_CH1, p.PPI_CH2, p.PPI_CH3, p.PPI_CH4, p.PPI_CH5, p.PPI_CH6,
    ];
    #[cfg(feature = "ack-diagnostics")]
    let channels = ppi_channels![
        p.PPI_CH0, p.PPI_CH1, p.PPI_CH2, p.PPI_CH3, p.PPI_CH4, p.PPI_CH5, p.PPI_CH6, p.PPI_CH7,
    ];

    let sessions = yip::init_central::<LINKS, _>(
        p.RADIO,
        p.TIMER0,
        channels,
        yip::CentralFixedPpi::new(p.PPI_CH20, p.PPI_CH27),
        yip::ppi_groups![p.PPI_GROUP0, p.PPI_GROUP1, p.PPI_GROUP2],
        (p.EGU2_CH0, p.EGU2_CH1, p.EGU2_CH2),
        Irqs,
        seed,
        yip::Config::default(),
    );
    yip::central::start();

    let b1 = Input::new_async(p.P0_11, Irqs, Pull::Up);
    let b2 = Input::new_async(p.P0_12, Irqs, Pull::Up);
    let b3 = Input::new_async(p.P0_24, Irqs, Pull::Up);
    let b4 = Input::new_async(p.P0_25, Irqs, Pull::Up);

    spawner.spawn(gpio_task(b1, b2, b3, b4).unwrap());

    defmt::debug!("Yip initialized");

    for (id, session) in sessions.into_iter().enumerate() {
        spawner.spawn(session_task(session, id).unwrap());
    }
}

#[embassy_executor::task(pool_size = LINKS)]
async fn session_task(session: YipSession, id: usize) {
    defmt::debug!("session {} start", id);
    let (rx, mut tx) = session.split();

    loop {
        // Button presses wait in COUNTS until the link is connected.
        let buttons = id == 0;
        let button = async move {
            if buttons {
                COUNTS.receive().await
            } else {
                core::future::pending().await
            }
        };

        match select(button, rx.read()).await {
            Either::First(pressed) => {
                let _ = tx.try_write(&pressed.to_le_bytes());
            }
            Either::Second(YipEvent::Connected | YipEvent::Disconnected) => {}
            Either::Second(YipEvent::Packet(packet)) => {
                drop(packet);
            }
        }
    }
}

use embassy_futures::select::{Either4, select4};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;

pub static COUNTS: Channel<CriticalSectionRawMutex, u32, 16> = Channel::new();

#[embassy_executor::task]
async fn gpio_task(
    mut b1: Input<'static, Async>,
    mut b2: Input<'static, Async>,
    mut b3: Input<'static, Async>,
    mut b4: Input<'static, Async>,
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
