//! Each eFuse is On, Off or Auto. Auto eFuses switch on predicates evaluated every
//! 100 ms, such as cooling temperatures. Change a mode with
//! `efuses::send_command(id, state)`, which CAN does for the `<Name>EfuseState`
//! messages. `efuse_task` sends each eFuse's state and current over CAN.

use cangen::ToCanFrame;
use defmt::debug;
use embassy_stm32::can::Frame;
use embassy_stm32::gpio::{Input, Level, Output, Pull, Speed};
use embassy_stm32::{Peri, peripherals};
use embassy_sync::blocking_mutex::raw::ThreadModeRawMutex;
use embassy_sync::channel::Channel;
use embassy_time::{Duration, Instant, Timer};
use uom::si::thermodynamic_temperature::degree_celsius;
use variant_count::VariantCount;

use crate::adc::{self, AdcMuxData};
use crate::faults::Fault;
use crate::{bms, can, dti, faults, pedals};

const V_REF: f32 = 3.3;
const MAX_TWELVE_BIT_RESOLUTION: u16 = 4095;

/// Discriminants match the `control_state` encoding in the CAN spec.
#[derive(Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum EfuseControlState {
    EfuseOn = 0,   // Hard set on
    EfuseAuto = 1, // Turns on and off under a specific predicate condition
    EfuseOff = 2,  // Hard set off
}

impl TryFrom<u8> for EfuseControlState {
    type Error = u8; // an unrecognized state number (not 0, 1, or 2)

    /// method for converting from u8 -> EfuseControlState enum
    fn try_from(control_state: u8) -> Result<EfuseControlState, Self::Error> {
        match control_state {
            0 => Ok(EfuseControlState::EfuseOn),
            1 => Ok(EfuseControlState::EfuseAuto),
            2 => Ok(EfuseControlState::EfuseOff),
            other => Err(other),
        }
    }
}

/// ENUM for all Efuses on the car
#[derive(Clone, Copy, PartialEq, Eq, VariantCount)]
pub enum EfuseId {
    EfuseDashboard,
    EfuseBrake,
    EfuseShutdown,
    EfuseLV,
    EfuseRadfan,
    EfuseFanbatt,
    EfusePump1,
    EfusePump2,
    EfuseBattbox,
    EfuseMC,
    EfuseSpare,
}

/// Operations to perform on a predicate
enum PredicateOperation {
    GREATER,
    LESS,
    GREQ,
    LEQ,
    EQ,
}

/// Predicate to use to determine state of an AUTO Efuse
pub struct AutoPredicate {
    value1: fn() -> f32,
    value2: fn() -> f32,
    operation: PredicateOperation,
}

/// Data corresponding to an Efuse
pub struct Efuse {
    efuse_id: EfuseId,
    en_pin: Output<'static>,
    er_pin: Input<'static>,
    scale: f32,
    control_state: EfuseControlState,
    auto_on_predicate: Option<AutoPredicate>,
    auto_off_predicate: Option<AutoPredicate>,
    min_switch_interval: Option<Duration>,
    last_auto_switch: Option<Instant>,
    to_frame: fn(&EfuseTelemetry) -> Frame,
}

/// One snapshot of everything an efuse CAN message carries.
pub struct EfuseTelemetry {
    pub adc: u16,
    pub voltage: f32,
    pub current: f32,
    pub faulted: bool,
    pub enabled: bool,
    pub control_state: EfuseControlState,
}
static COMMAND: Channel<ThreadModeRawMutex, EfuseCommand, 11> = Channel::new();

/// requests for can to send to efuses
pub struct EfuseCommand {
    pub efuse_id: EfuseId,
    pub efuse_control_state: EfuseControlState,
}

impl EfuseCommand {
    pub fn get_id(&self) -> EfuseId {
        self.efuse_id
    }
}

pub fn send_command(efuse_id: EfuseId, efuse_control_state: u8) {
    if let Ok(efuse_control_state) = EfuseControlState::try_from(efuse_control_state) {
        let efuse_command = EfuseCommand {
            efuse_id,
            efuse_control_state,
        };
        if COMMAND.try_send(efuse_command).is_err() {
            debug!("EfuseCommand queue full, dropped.");
        }
    } else {
        debug!("Unexpected efuse control state: {}", efuse_control_state);
    }
}

/// Common shape of every `<Name>Efuse` cangen message.
trait EfuseMsg: ToCanFrame {
    fn build(t: &EfuseTelemetry) -> Self;
}

// macro for a single function to build an EFUSE CAN Frame
macro_rules! impl_efuse_msg {
    ($($ty:ident),* $(,)?) => {$(
        impl EfuseMsg for cangen::$ty {
            fn build(t: &EfuseTelemetry) -> Self {
                cangen::$ty::new()
                    .with_ADC(t.adc)
                    .with_voltage(t.voltage)
                    .with_current(t.current)
                    .with_is_faulted(t.faulted as u8)
                    .with_is_enabled(t.enabled as u8)
                    .with_control_state(t.control_state as u8)
            }
        }
    )*};
}

impl_efuse_msg!(
    DashboardEfuse,
    BrakeEfuse,
    ShutdownEfuse,
    LvEfuse,
    RadfanEfuse,
    FanbattEfuse,
    PumponeEfuse,
    PumptwoEfuse,
    BattboxEfuse,
    McEfuse,
    SpareEfuse,
);

/// Builder pattern for converting EfuseMsg into a frame
fn frame_for<M: EfuseMsg>(t: &EfuseTelemetry) -> Frame {
    M::build(t).to_can_frame()
}

const GAIN_IMON: f32 = 27.9e-6;

/// Volts-per-amp scale factor for a given IMON sense resistor (ohms).
const fn scale(r_imon: f32) -> f32 {
    1.0 / (GAIN_IMON * r_imon * 1000.0)
}

pub struct EfusePins {
    pub dashboard_en: Peri<'static, peripherals::PD0>,
    pub dashboard_er: Peri<'static, peripherals::PD1>,
    pub brake_en: Peri<'static, peripherals::PD8>,
    pub brake_er: Peri<'static, peripherals::PD9>,
    pub shutdown_en: Peri<'static, peripherals::PG6>,
    pub shutdown_er: Peri<'static, peripherals::PG7>,
    pub lv_en: Peri<'static, peripherals::PD6>,
    pub lv_er: Peri<'static, peripherals::PD7>,
    pub radfan_en: Peri<'static, peripherals::PG4>,
    pub radfan_er: Peri<'static, peripherals::PG5>,
    pub fanbatt_en: Peri<'static, peripherals::PD10>,
    pub fanbatt_er: Peri<'static, peripherals::PD11>,
    pub pump1_en: Peri<'static, peripherals::PD12>,
    pub pump1_er: Peri<'static, peripherals::PD13>,
    pub pump2_en: Peri<'static, peripherals::PD14>,
    pub pump2_er: Peri<'static, peripherals::PD15>,
    pub battbox_en: Peri<'static, peripherals::PF2>,
    pub battbox_er: Peri<'static, peripherals::PF3>,
    pub mc_en: Peri<'static, peripherals::PF4>,
    pub mc_er: Peri<'static, peripherals::PF5>,
    pub spare_en: Peri<'static, peripherals::PG10>,
    pub spare_er: Peri<'static, peripherals::PG11>,
}

const ER_PULL: Pull = Pull::Up;
const EN_SPEED: Speed = Speed::Low;

const COOLING_ON_TEMP: f32 = 45.0;
const COOLING_OFF_TEMP: f32 = 40.0;
const PUMP_SWITCH_INTERVAL: Duration = Duration::from_secs(5);

impl Efuse {
    pub fn new(
        efuse_id: EfuseId,
        en_pin: Output<'static>,
        er_pin: Input<'static>,
        scale_factor: f32,
        default_state: EfuseControlState,
        auto_on_predicate: Option<AutoPredicate>,
        auto_off_predicate: Option<AutoPredicate>,
        to_frame: fn(&EfuseTelemetry) -> Frame,
    ) -> Self {
        Efuse {
            efuse_id,
            en_pin,
            er_pin,
            scale: scale(scale_factor),
            control_state: default_state,
            auto_on_predicate,
            auto_off_predicate,
            min_switch_interval: None,
            last_auto_switch: None,
            to_frame,
        }
    }

    fn with_min_switch_interval(mut self, interval: Duration) -> Self {
        self.min_switch_interval = Some(interval);
        self
    }

    fn evaluate(auto_mode_predicate: &Option<AutoPredicate>) -> bool {
        if let Some(auto_mode_predicate) = auto_mode_predicate {
            match auto_mode_predicate.operation {
                PredicateOperation::LESS => {
                    (auto_mode_predicate.value1)() < (auto_mode_predicate.value2)()
                }
                PredicateOperation::GREATER => {
                    (auto_mode_predicate.value1)() > (auto_mode_predicate.value2)()
                }
                PredicateOperation::GREQ => {
                    (auto_mode_predicate.value1)() >= (auto_mode_predicate.value2)()
                }
                PredicateOperation::LEQ => {
                    (auto_mode_predicate.value1)() <= (auto_mode_predicate.value2)()
                }
                PredicateOperation::EQ => {
                    (auto_mode_predicate.value1)() == (auto_mode_predicate.value2)()
                }
            }
        } else {
            false
        }
    }

    fn auto_set(&mut self) {
        if let (Some(interval), Some(last)) = (self.min_switch_interval, self.last_auto_switch)
            && last.elapsed() < interval
        {
            return;
        }

        if Self::evaluate(&self.auto_on_predicate) {
            self.enable();
            self.last_auto_switch = Some(Instant::now());
        } else if Self::evaluate(&self.auto_off_predicate) {
            self.disable();
            self.last_auto_switch = Some(Instant::now());
        }
    }

    pub fn init_all(pins: EfusePins) -> [Efuse; EfuseId::VARIANT_COUNT] {
        [
            Efuse::new(
                EfuseId::EfuseDashboard,
                Output::new(pins.dashboard_en, Level::Low, EN_SPEED),
                Input::new(pins.dashboard_er, ER_PULL),
                39.0,
                EfuseControlState::EfuseOn,
                None,
                None,
                frame_for::<cangen::DashboardEfuse>,
            ),
            Efuse::new(
                EfuseId::EfuseBrake,
                Output::new(pins.brake_en, Level::Low, EN_SPEED),
                Input::new(pins.brake_er, ER_PULL),
                200.0,
                EfuseControlState::EfuseAuto,
                Some(AutoPredicate {
                    value1: || (pedals::get_brake_pressed() as u8) as f32,
                    value2: || 1.0,
                    operation: PredicateOperation::EQ,
                }),
                Some(AutoPredicate {
                    value1: || (pedals::get_brake_pressed() as u8) as f32,
                    value2: || 0.0,
                    operation: PredicateOperation::EQ,
                }),
                frame_for::<cangen::BrakeEfuse>,
            ),
            Efuse::new(
                EfuseId::EfuseShutdown,
                Output::new(pins.shutdown_en, Level::High, EN_SPEED),
                Input::new(pins.shutdown_er, ER_PULL),
                110.0,
                EfuseControlState::EfuseOn,
                None,
                None,
                frame_for::<cangen::ShutdownEfuse>,
            ),
            Efuse::new(
                EfuseId::EfuseLV,
                Output::new(pins.lv_en, Level::High, EN_SPEED),
                Input::new(pins.lv_er, ER_PULL),
                39.0,
                EfuseControlState::EfuseOn,
                None,
                None,
                frame_for::<cangen::LvEfuse>,
            ),
            Efuse::new(
                EfuseId::EfuseRadfan,
                Output::new(pins.radfan_en, Level::Low, EN_SPEED),
                Input::new(pins.radfan_er, ER_PULL),
                56.0,
                EfuseControlState::EfuseAuto,
                Some(AutoPredicate {
                    value1: || dti::get_motor_temp().get::<degree_celsius>(),
                    value2: || COOLING_ON_TEMP,
                    operation: PredicateOperation::GREQ,
                }),
                Some(AutoPredicate {
                    value1: || dti::get_motor_temp().get::<degree_celsius>(),
                    value2: || COOLING_OFF_TEMP,
                    operation: PredicateOperation::LEQ,
                }),
                frame_for::<cangen::RadfanEfuse>,
            ),
            Efuse::new(
                EfuseId::EfuseFanbatt,
                Output::new(pins.fanbatt_en, Level::Low, EN_SPEED),
                Input::new(pins.fanbatt_er, ER_PULL),
                27.0,
                EfuseControlState::EfuseAuto,
                Some(AutoPredicate {
                    value1: || bms::get_battery_box_temp().get::<degree_celsius>(),
                    value2: || COOLING_ON_TEMP,
                    operation: PredicateOperation::GREQ,
                }),
                Some(AutoPredicate {
                    value1: || bms::get_battery_box_temp().get::<degree_celsius>(),
                    value2: || COOLING_OFF_TEMP,
                    operation: PredicateOperation::LEQ,
                }),
                frame_for::<cangen::FanbattEfuse>,
            ),
            Efuse::new(
                EfuseId::EfusePump1,
                Output::new(pins.pump1_en, Level::Low, EN_SPEED),
                Input::new(pins.pump1_er, ER_PULL),
                47.0,
                EfuseControlState::EfuseAuto,
                Some(AutoPredicate {
                    value1: || dti::get_controller_temp().get::<degree_celsius>(),
                    value2: || COOLING_ON_TEMP,
                    operation: PredicateOperation::GREQ,
                }),
                Some(AutoPredicate {
                    value1: || dti::get_controller_temp().get::<degree_celsius>(),
                    value2: || COOLING_OFF_TEMP,
                    operation: PredicateOperation::LEQ,
                }),
                frame_for::<cangen::PumponeEfuse>,
            )
            .with_min_switch_interval(PUMP_SWITCH_INTERVAL),
            Efuse::new(
                EfuseId::EfusePump2,
                Output::new(pins.pump2_en, Level::Low, EN_SPEED),
                Input::new(pins.pump2_er, ER_PULL),
                47.0,
                EfuseControlState::EfuseAuto,
                Some(AutoPredicate {
                    value1: || {
                        if !faults::fault_active(Fault::MOTOR_TEMP_SENSOR_FAULT) {
                            dti::get_motor_temp().get::<degree_celsius>()
                        } else {
                            0.0
                        }
                    },
                    value2: || COOLING_ON_TEMP,
                    operation: PredicateOperation::GREQ,
                }),
                Some(AutoPredicate {
                    value1: || dti::get_motor_temp().get::<degree_celsius>(),
                    value2: || COOLING_OFF_TEMP,
                    operation: PredicateOperation::LEQ,
                }),
                frame_for::<cangen::PumptwoEfuse>,
            )
            .with_min_switch_interval(PUMP_SWITCH_INTERVAL),
            Efuse::new(
                EfuseId::EfuseBattbox,
                Output::new(pins.battbox_en, Level::High, EN_SPEED),
                Input::new(pins.battbox_er, ER_PULL),
                56.0,
                EfuseControlState::EfuseOn,
                None,
                None,
                frame_for::<cangen::BattboxEfuse>,
            ),
            Efuse::new(
                EfuseId::EfuseMC,
                Output::new(pins.mc_en, Level::Low, EN_SPEED),
                Input::new(pins.mc_er, ER_PULL),
                56.0,
                EfuseControlState::EfuseOn,
                None,
                None,
                frame_for::<cangen::McEfuse>,
            ),
            // Spare has no IMON sense resistor and no ADC channel, so its scale
            // is never used: `AdcMux::get_efuse_data` returns None for it.
            Efuse::new(
                EfuseId::EfuseSpare,
                Output::new(pins.spare_en, Level::Low, EN_SPEED),
                Input::new(pins.spare_er, ER_PULL),
                0.0,
                EfuseControlState::EfuseAuto,
                Some(AutoPredicate {
                    value1: || dti::get_controller_temp().get::<degree_celsius>(),
                    value2: || COOLING_ON_TEMP,
                    operation: PredicateOperation::GREQ,
                }),
                Some(AutoPredicate {
                    value1: || dti::get_controller_temp().get::<degree_celsius>(),
                    value2: || COOLING_OFF_TEMP,
                    operation: PredicateOperation::LEQ,
                }),
                frame_for::<cangen::SpareEfuse>,
            )
            .with_min_switch_interval(PUMP_SWITCH_INTERVAL),
        ]
    }

    pub fn get_id(&self) -> EfuseId {
        self.efuse_id
    }

    pub fn enable(&mut self) {
        self.en_pin.set_high();
    }

    pub fn disable(&mut self) {
        self.en_pin.set_low();
    }

    pub fn update_control_state(&mut self, new_control_state: EfuseControlState) {
        self.control_state = new_control_state;
    }

    pub fn get_control_state(&self) -> EfuseControlState {
        self.control_state
    }

    pub fn get_data(&self, adc_data: &AdcMuxData) -> Option<(f32, f32)> {
        if let Some(data) = adc_data.get_efuse_data(self.efuse_id) {
            let voltage = data as f32 / MAX_TWELVE_BIT_RESOLUTION as f32 * V_REF;
            let current = voltage * self.scale;
            Some((voltage, current))
        } else {
            None
        }
    }

    pub fn is_enabled(&self) -> bool {
        self.en_pin.is_set_high()
    }

    pub fn is_faulted(&self) -> bool {
        self.er_pin.is_low()
    }

    pub fn telemetry(&self, adc_data: &AdcMuxData) -> EfuseTelemetry {
        let (voltage, current) = self.get_data(adc_data).unwrap_or((0.0, 0.0));
        EfuseTelemetry {
            adc: adc_data.get_efuse_data(self.efuse_id).unwrap_or(0),
            voltage,
            current,
            faulted: self.is_faulted(),
            enabled: self.is_enabled(),
            control_state: self.control_state,
        }
    }

    pub fn to_frame(&self, adc_data: &AdcMuxData) -> Frame {
        (self.to_frame)(&self.telemetry(adc_data))
    }
}

const EFUSE_PERIOD: Duration = Duration::from_millis(100);

#[embassy_executor::task]
pub async fn efuse_task(pins: EfusePins) {
    let mut efuses: [Efuse; _] = Efuse::init_all(pins);

    loop {
        while let Ok(command) = COMMAND.try_receive() {
            if let Some(efuse) = efuses.get_mut(command.get_id() as usize) {
                efuse.update_control_state(command.efuse_control_state);
            }
        }
        for efuse in &mut efuses {
            match efuse.get_control_state() {
                EfuseControlState::EfuseOn => efuse.enable(),
                EfuseControlState::EfuseAuto => efuse.auto_set(),
                EfuseControlState::EfuseOff => efuse.disable(),
            }
        }

        let adc = adc::data().await;

        // send out CAN message for each EFUSE
        for efuse in &efuses {
            can::send_outgoing(efuse.to_frame(&adc));
        }

        can::send_outgoing(
            cangen::DtiMotorTempAsReportedByVcu::new()
                .with_temp(dti::get_motor_temp().get::<degree_celsius>())
                .to_can_frame(),
        );
        can::send_outgoing(
            cangen::DtiControllerTempAsReportedByVcu::new()
                .with_temp(dti::get_controller_temp().get::<degree_celsius>())
                .to_can_frame(),
        );
        can::send_outgoing(
            cangen::BmsBattboxTempAsReportedByVcu::new()
                .with_temp(bms::get_battery_box_temp().get::<degree_celsius>())
                .to_can_frame(),
        );
        can::send_outgoing(
            cangen::BrakeStateAsReportedByVcu::new()
                .with_brake_state(pedals::get_brake_pressed())
                .to_can_frame(),
        );

        Timer::after(EFUSE_PERIOD).await;
    }
}
