//! Send from any task with `can::send_outgoing(msg.to_can_frame())`. It never
//! blocks: if the queue is full it is cleared and `CAN_OUTGOING_FAULT` is raised.
//! `can_inbox_task` decodes every received frame and hands it to its module, and
//! raises `CAN_INCOMING_FAULT` after 3 s with no frames. New inbound messages
//! also need a filter slot in `init`.

use crate::bms::{PrechargeState, set_precharge_state};
use crate::faults::trigger_fault;
use crate::{bms, buttons, dti, efuses, faults, lightning, rtds, shutdown};
use can_handler::{ExtFilter, NerCan, StdFilter};
use cangen::{CanMessage, Msg};
use defmt::debug;
use embassy_stm32::can::Frame;
use embassy_stm32::can::filter::{ExtendedFilterSlot, StandardFilterSlot};
use embassy_stm32::can::{CanConfigurator, CanRx, CanTx};
use embassy_stm32::can::{IT0InterruptHandler, IT1InterruptHandler};
use embassy_stm32::{Peri, bind_interrupts, peripherals};
use embassy_sync::blocking_mutex::raw::ThreadModeRawMutex;
use embassy_sync::channel::{Channel, DynamicReceiver, DynamicSender};
use embassy_time::{Duration, WithTimeout};
use uom::si::angular_velocity::revolution_per_minute;
use uom::si::electric_current::ampere;
use uom::si::f32::{AngularVelocity, ElectricCurrent, ThermodynamicTemperature as Temperature};
use uom::si::thermodynamic_temperature::degree_celsius;

bind_interrupts!(struct Irqs {
    FDCAN2_IT0 => IT0InterruptHandler<peripherals::FDCAN2>;
    FDCAN2_IT1 => IT1InterruptHandler<peripherals::FDCAN2>;
});

/// Capacity of each CAN channel, in `Frame`s.
pub const CHANNEL_SIZE: usize = 256;

/// Frames received off the bus, waiting to be parsed by the rest of the program.
static INCOMING: Channel<ThreadModeRawMutex, Frame, CHANNEL_SIZE> = Channel::new();
/// Frames queued by the program, waiting to go out on the bus.
static OUTGOING: Channel<ThreadModeRawMutex, Frame, CHANNEL_SIZE> = Channel::new();

/// Peripherals the CAN bus is wired to.
pub struct CanPins {
    pub can: Peri<'static, peripherals::FDCAN2>,
    pub rx: Peri<'static, peripherals::PB5>,
    pub tx: Peri<'static, peripherals::PB6>,
}

/// initializes FDCAN peripheral and returns the split CanTx and CanRx structs
pub fn init(
    pins: CanPins,
) -> (
    CanTx<'static>,
    CanRx<'static>,
    DynamicReceiver<'static, Frame>,
    DynamicSender<'static, Frame>,
    DynamicSender<'static, Frame>,
) {
    let configurator = CanConfigurator::new(pins.can, pins.rx, pins.tx, Irqs);

    const SLOT_1: StdFilter = StdFilter {
        slot: StandardFilterSlot::_1,
        id1: cangen::CellTemperatures::ID,
        id2: Some(cangen::MaxDcCurrentCommand::ID),
    };

    const SLOT_2: StdFilter = StdFilter {
        slot: StandardFilterSlot::_2,
        id1: cangen::FrontWheelRpm::ID,
        id2: Some(cangen::TempsFaultCodeStatus::ID),
    };

    const SLOT_3: StdFilter = StdFilter {
        slot: StandardFilterSlot::_3,
        id1: cangen::ErpmDutyInputVoltageStatus::ID,
        id2: Some(cangen::CurrentsStatus::ID),
    };

    const SLOT_4: StdFilter = StdFilter {
        slot: StandardFilterSlot::_4,
        id1: cangen::PrechargeStatus::ID,
        id2: Some(cangen::WheelButtons::ID),
    };

    const SLOT_5: StdFilter = StdFilter {
        slot: StandardFilterSlot::_5,
        id1: cangen::ShutdownAsReadByBms::ID,
        id2: None,
    };

    const SLOT_6: StdFilter = StdFilter {
        slot: StandardFilterSlot::_6,
        id1: cangen::VcuBootRequest::ID,
        id2: None,
    };

    const SLOT_1E: ExtFilter = ExtFilter {
        slot: ExtendedFilterSlot::_1,
        id1: cangen::RtdsCommandMessage::ID,
        id2: Some(cangen::LightningPulseMessage::ID),
    };

    const SLOT_2E: ExtFilter = ExtFilter {
        slot: ExtendedFilterSlot::_2,
        id1: cangen::DashboardEfuseState::ID,
        id2: Some(cangen::BrakeEfuseState::ID),
    };

    const SLOT_3E: ExtFilter = ExtFilter {
        slot: ExtendedFilterSlot::_3,
        id1: cangen::ShutdownEfuseState::ID,
        id2: Some(cangen::LvEfuseState::ID),
    };

    const SLOT_4E: ExtFilter = ExtFilter {
        slot: ExtendedFilterSlot::_4,
        id1: cangen::RadfanEfuseState::ID,
        id2: Some(cangen::FanbattEfuseState::ID),
    };

    const SLOT_5E: ExtFilter = ExtFilter {
        slot: ExtendedFilterSlot::_5,
        id1: cangen::PumponeEfuseState::ID,
        id2: Some(cangen::PumptwoEfuseState::ID),
    };

    const SLOT_6E: ExtFilter = ExtFilter {
        slot: ExtendedFilterSlot::_6,
        id1: cangen::BattboxEfuseState::ID,
        id2: Some(cangen::McEfuseState::ID),
    };

    const SLOT_7E: ExtFilter = ExtFilter {
        slot: ExtendedFilterSlot::_7,
        id1: cangen::SpareEfuseState::ID,
        id2: None,
    };

    let can = NerCan::init(configurator)
        .with_standard_filters(&[SLOT_1, SLOT_2, SLOT_3, SLOT_4, SLOT_5, SLOT_6])
        .with_extended_filters(&[
            SLOT_1E, SLOT_2E, SLOT_3E, SLOT_4E, SLOT_5E, SLOT_6E, SLOT_7E,
        ]);
    let (tx, rx, _props) = can.start();

    (
        tx,
        rx,
        OUTGOING.dyn_receiver(),
        OUTGOING.dyn_sender(),
        INCOMING.dyn_sender(),
    )
}

pub fn send_outgoing(frame: Frame) {
    if OUTGOING.try_send(frame).is_err() {
        OUTGOING.clear();
        trigger_fault(faults::Fault::CAN_OUTGOING_FAULT);
    }
}

#[embassy_executor::task]
pub async fn can_inbox_task(mut bootloader: boot_control::Bootloader<'static>) -> ! {
    use crate::efuses::EfuseId::*;

    loop {
        let Ok(frame) = INCOMING
            .receive()
            .with_timeout(Duration::from_millis(3000))
            .await
        else {
            trigger_fault(faults::Fault::CAN_INCOMING_FAULT);
            continue;
        };
        match Msg::decode(&frame) {
            Some(Msg::VcuBootRequest(_)) => {
                if boot_control::is_valid_request(frame.data()) {
                    // Begin cleanup before reset: add application-specific shutdown here.

                    // End cleanup before reset.
                    bootloader.enter_bootloader();
                }
            }
            Some(Msg::LightningPulseMessage(_)) => lightning::lightning_handle_pulse_message(),
            Some(Msg::CellTemperatures(m)) => {
                bms::set_battery_box_temp(Temperature::new::<degree_celsius>(m.avg_val()))
            }
            Some(Msg::PrechargeStatus(m)) => match PrechargeState::try_from(m.precharge_status()) {
                Ok(state) => set_precharge_state(state),
                Err(e) => debug!("Unknown precharge state: {}", e),
            },
            Some(Msg::ShutdownAsReadByBms(m)) => {
                shutdown::update_bms_shutdown(m.shutdown_state().into())
            }
            Some(Msg::MaxDcCurrentCommand(_)) => bms::bms_handle_dcl_message(),

            Some(Msg::FrontWheelRpm(_)) => {}
            Some(Msg::ErpmDutyInputVoltageStatus(m)) => {
                dti::set_rpm(AngularVelocity::new::<revolution_per_minute>(
                    m.erpm() as f32 / dti::POLE_PAIRS,
                ))
            }
            Some(Msg::TempsFaultCodeStatus(m)) => {
                if m.motor_temp() > 125.0 {
                    faults::trigger_fault(faults::Fault::MOTOR_TEMP_SENSOR_FAULT);
                }
                dti::set_motor_temp(Temperature::new::<degree_celsius>(m.motor_temp()));
                dti::set_controller_temp(Temperature::new::<degree_celsius>(m.controller_temp()));
            }
            Some(Msg::CurrentsStatus(m)) => {
                dti::set_ac_current(ElectricCurrent::new::<ampere>(m.ac_current()));
                dti::set_dc_current(ElectricCurrent::new::<ampere>(m.dc_current()));
            }

            Some(Msg::DashboardEfuseState(m)) => efuses::send_command(EfuseDashboard, m.state()),
            Some(Msg::BrakeEfuseState(m)) => efuses::send_command(EfuseBrake, m.state()),
            Some(Msg::ShutdownEfuseState(m)) => efuses::send_command(EfuseShutdown, m.state()),
            Some(Msg::LvEfuseState(m)) => efuses::send_command(EfuseLV, m.state()),
            Some(Msg::RadfanEfuseState(m)) => efuses::send_command(EfuseRadfan, m.state()),
            Some(Msg::FanbattEfuseState(m)) => efuses::send_command(EfuseFanbatt, m.state()),
            Some(Msg::PumponeEfuseState(m)) => efuses::send_command(EfusePump1, m.state()),
            Some(Msg::PumptwoEfuseState(m)) => efuses::send_command(EfusePump2, m.state()),
            Some(Msg::BattboxEfuseState(m)) => efuses::send_command(EfuseBattbox, m.state()),
            Some(Msg::McEfuseState(m)) => efuses::send_command(EfuseMC, m.state()),
            Some(Msg::SpareEfuseState(m)) => efuses::send_command(EfuseSpare, m.state()),

            Some(Msg::RtdsCommandMessage(m)) => match rtds::RtdsCommand::try_from(m.command()) {
                Ok(cmd) => {
                    if rtds::send(cmd).is_err() {
                        debug!("Failed to forward RTDS CAN command");
                    }
                }
                Err(byte) => debug!("Unknown message {}", byte),
            },
            Some(Msg::WheelButtons(m)) => match buttons::Button::try_from(m.button_id()) {
                Ok(button) => buttons::register_press(button),
                Err(e) => debug!("Unknown button pressed: {}", e),
            },

            Some(m) => debug!("Received unhandled message: {}", m.name()),
            None => debug!("Failed to decode CAN message"),
        }
    }
}
