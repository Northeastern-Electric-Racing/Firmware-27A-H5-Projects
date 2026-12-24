#![no_std]
#![no_main]

use cortex_m::peripheral::SCB;
use cortex_m_rt::{ExceptionFrame, exception};
use defmt::debug;
use defmt::info;
use embassy_executor::Spawner;
use embassy_stm32::Config;
use embassy_stm32::time::Hertz;
use embassy_stm32::wdg::IndependentWatchdog;
use embassy_time::Timer;
use {defmt_rtt as _, panic_probe as _};

mod adc;
mod bms;
mod buttons;
mod can;
mod debug;
mod dti;
mod efuses;
mod ethernet;
mod faults;
mod lightning;
mod pedals;
mod peripherals;
mod rtds;
mod shutdown;
mod statemachine;

use crate::can::can_inbox_task;
use crate::peripherals::{I2C2Resources, SPI2Resources};
use crate::shutdown::ShutdownInputs;
use crate::shutdown::report_shutdown_task;
use adc::{Adc1Resources, adc1_task};
use can::CanPins;
use efuses::{EfusePins, efuse_task};
use pedals::analog::AdcPedalsResources;
use pedals::pedals_task;

#[embassy_executor::main]
async fn main(spawner: Spawner) -> ! {
    info!("Initializing project...");

    // Clock
    let mut config = Config::default();
    {
        use embassy_stm32::rcc::mux::*;
        use embassy_stm32::rcc::*;

        config.rcc.hsi48 = Some(Default::default());
        config.rcc.hse = Some(Hse {
            freq: Hertz::mhz(25),
            mode: HseMode::Oscillator,
        });
        config.rcc.pll1 = Some(Pll {
            source: PllSource::Hse,
            prediv: PllPreDiv::Div2,
            mul: PllMul::Mul32,
            divp: Some(PllDiv::Div2),
            divq: Some(PllDiv::Div2),
            divr: Some(PllDiv::Div2),
        });
        config.rcc.sys = Sysclk::Pll1P;
        config.rcc.ahb_pre = AHBPrescaler::Div1;
        config.rcc.apb1_pre = APBPrescaler::Div2;
        config.rcc.apb2_pre = APBPrescaler::Div2;
        config.rcc.apb3_pre = APBPrescaler::Div2;

        config.rcc.pll2 = Some(Pll {
            source: PllSource::Hse,
            prediv: PllPreDiv::Div5,
            mul: PllMul::Mul64,
            divp: Some(PllDiv::Div5),
            divq: Some(PllDiv::Div5),
            divr: Some(PllDiv::Div5),
        });

        config.rcc.mux.lpuart1sel = Lpusartsel::Pclk3;
        config.rcc.mux.uart4sel = Usartsel::Pclk1;

        config.rcc.mux.spi1sel = Spi1sel::Pll2P;
        config.rcc.mux.spi2sel = Spi2sel::Pll2P;
        config.rcc.mux.spi3sel = Spi3sel::Pll2P;

        config.rcc.mux.fdcan12sel = Fdcansel::Pll2Q;

        config.rcc.voltage_scale = VoltageScale::Scale1;
    }

    let p = embassy_stm32::init(config);

    // CAN
    let (can_tx_half, can_rx_half, outgoing_receiver, outgoing_sender, incoming_sender) =
        can::init(CanPins {
            can: p.FDCAN2,
            rx: p.PB5,
            tx: p.PB6,
        });
    let mut bootloader = boot_control::Bootloader::new(p.FLASH);
    spawner.spawn(
        can_handler::can_tx(can_tx_half, outgoing_receiver, outgoing_sender)
            .expect("Failed to spawn ner_can::can_tx()."),
    );
    spawner.spawn(
        can_handler::can_rx(can_rx_half, incoming_sender)
            .expect("Failed to spawn ner_can::can_rx()."),
    );
    // Confirm basic startup to prevent rollback on the next reset.
    // Device initialization continues in application tasks.
    bootloader
        .confirm_boot()
        .expect("Failed to confirm application startup");
    spawner.spawn(can_inbox_task(bootloader).expect("Failed to spawn can::can_inbox_task()."));

    // Ethernet
    spawner.spawn(
        ethernet::ethernet_task(
            spawner,
            ethernet::EthernetResources {
                phy_reset: p.PE10,
                rng: p.RNG,
                eth: p.ETH,
                ref_clk: p.PA1,
                crs: p.PA7,
                rx_d0: p.PC4,
                rx_d1: p.PC5,
                tx_d0: p.PB12,
                tx_d1: p.PB15,
                tx_en: p.PA5,
                sma: p.ETH_SMA,
                mdio: p.PA2,
                mdc: p.PC1,
            },
        )
        .expect("Failed to spawn ethernet::ethernet_task()."),
    );

    // ADC1 + analog mux
    spawner.spawn(
        adc1_task(Adc1Resources {
            adc: p.ADC1,
            dma: p.GPDMA1_CH0,
            dash: p.PA6,
            mux1: p.PA0,
            mux3: p.PB1,
            mux4: p.PB0,
            fanbatt: p.PF12,
            pump1: p.PF11,
            pump2: p.PC3,
            mc: p.PA4,
            mux2: p.PA3,
            sel1: p.PC6,
            sel2: p.PC7,
            sel3: p.PC8,
            sel4: p.PC9,
        })
        .expect("Failed to spawn adc::adc1_task()."),
    );

    // Pedals
    spawner.spawn(
        pedals_task(AdcPedalsResources {
            adc: p.ADC2,
            dma: p.GPDMA1_CH4,
            apps1: p.PC2,
            apps2: p.PC0,
            bse1: p.PF13,
            bse2: p.PF14,
        })
        .expect("Failed to spawn pedals::pedals_task"),
    );

    // eFuses
    spawner.spawn(
        efuse_task(EfusePins {
            dashboard_en: p.PD0,
            dashboard_er: p.PD1,
            brake_en: p.PD8,
            brake_er: p.PD9,
            shutdown_en: p.PG6,
            shutdown_er: p.PG7,
            lv_en: p.PD6,
            lv_er: p.PD7,
            radfan_en: p.PG4,
            radfan_er: p.PG5,
            fanbatt_en: p.PD10,
            fanbatt_er: p.PD11,
            pump1_en: p.PD12,
            pump1_er: p.PD13,
            pump2_en: p.PD14,
            pump2_er: p.PD15,
            battbox_en: p.PF2,
            battbox_er: p.PF3,
            mc_en: p.PF4,
            mc_er: p.PF5,
            spare_en: p.PG10,
            spare_er: p.PG11,
        })
        .expect("Failed to spawn efuses::efuse_task()."),
    );

    // BMS Monitor
    spawner
        .spawn(bms::bms_can_monitor_task().expect("Failed to spawn bms::bms_can_monitor_task()."));

    // Statemachine
    spawner.spawn(
        statemachine::statemachine_task(p.PG15)
            .expect("Failed to spawn statemachine::statemachine_task()."),
    );
    spawner.spawn(faults::fault_task().expect("failed to spawn faults::fault_task()"));

    // Buttons
    spawner.spawn(buttons::button_task().expect("Failed to spawn buttons::button_task()."));

    // Shutdown monitor
    spawner.spawn(
        report_shutdown_task(ShutdownInputs {
            bms: p.PF6,
            bots: p.PF7,
            bspd: p.PF9,
            hv_c: p.PF10,
            hvd: p.PF15,
            imd: p.PE0,
            ckpt: p.PG2,
            inertia_sw: p.PG3,
            tsms: p.PG9,
        })
        .expect("Failed to spawn shutdown::report_shutdown_task()."),
    );

    // Peripherals
    spawner.spawn(
        peripherals::i2c_peripherals_task(I2C2Resources {
            i2c: p.I2C2,
            scl: p.PF1,
            sda: p.PF0,
        })
        .expect("Failed to spawn peripherals::i2c_peripherals_task()."),
    );

    spawner.spawn(
        peripherals::spi_peripherals_task(SPI2Resources {
            spi: p.SPI2,
            sck: p.PA12,
            mosi: p.PG1,
            miso: p.PB14,
            cs: p.PB9,
            tx_dma: p.GPDMA1_CH2,
            rx_dma: p.GPDMA1_CH3,
        })
        .expect("Failed to spawn peripherals::spi_peripherals_task()."),
    );

    // LFIU current + LV battery voltage
    spawner.spawn(
        peripherals::adc_peripherals_task()
            .expect("Failed to spawn peripherals::adc_peripherals_task()."),
    );

    // RTDS
    spawner.spawn(rtds::rtds_task(p.PD2).expect("Failed to spawn rtds::rtds_task()."));

    // Lightning CAN monitor
    spawner.spawn(
        lightning::lightning_can_monitor_task()
            .expect("Failed to spawn lightning::lightning_can_monitor_task()."),
    );

    // Debug
    spawner.spawn(
        debug::debug_task(debug::DebugResources {
            red_led: p.PE3,
            green_led: p.PE4,
            button: p.PE2,
            button_exti: p.EXTI2,
        })
        .expect("Failed to spawn debug::debug_task()."),
    );

    // Watchdog
    let mut watchdog = IndependentWatchdog::new(p.IWDG, 1_000_000);
    watchdog.unleash();

    loop {
        debug!("Status: Alive");

        watchdog.pet();
        debug::enable_red_led();
        debug::disable_green_led();
        Timer::after_millis(500).await;

        watchdog.pet();
        debug::disable_red_led();
        debug::enable_green_led();
        Timer::after_millis(500).await;
    }
}

#[exception]
unsafe fn HardFault(_frame: &ExceptionFrame) -> ! {
    SCB::sys_reset() // <- you could do something other than reset
}
