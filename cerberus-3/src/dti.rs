//! Holds the latest DTI motor controller telemetry (RPM, currents, temperatures)
//! set by `can.rs`, and derives vehicle speed from it. `set_torque` and
//! `set_regen` filter the command and send it to the controller.

use crate::can;
use cangen::ToCanFrame;
use core::cell::RefCell;
use core::marker::PhantomData;
use embassy_sync::blocking_mutex::Mutex as BlockingMutex;
use embassy_sync::blocking_mutex::raw::ThreadModeRawMutex;
use uom::ConstZero;
use uom::si::electric_current::ampere;
use uom::si::f32::{AngularVelocity, Torque, Velocity};
use uom::si::f32::{ElectricCurrent, Length, ThermodynamicTemperature as Temperature};
use uom::si::length::inch;
use uom::si::torque::newton_meter;

pub const SAMPLES: usize = 3;
pub const POLE_PAIRS: f32 = 10.0;
pub const GEAR_RATIO: f32 = 39.0 / 13.0;
pub const KT: f32 = 0.61;
pub const TIRE_DIAMETER_INCHES: f32 = 16.0;
const ZERO_CELSIUS: Temperature = Temperature {
    dimension: PhantomData,
    units: PhantomData,
    value: 273.15,
};

pub struct DtiState {
    rpm: AngularVelocity,
    ac_current: ElectricCurrent,
    dc_current: ElectricCurrent,
    controller_temp: Temperature,
    motor_temp: Temperature,
}
impl DtiState {
    pub const fn new() -> Self {
        Self {
            rpm: AngularVelocity::ZERO,
            ac_current: ElectricCurrent::ZERO,
            dc_current: ElectricCurrent::ZERO,
            controller_temp: ZERO_CELSIUS,
            motor_temp: ZERO_CELSIUS,
        }
    }
}

/// Moving-average filter for torque and regen commands sent to the motor controller.
#[derive(Debug, Clone, Copy)]
pub struct FilterState {
    torque_buf: [f32; SAMPLES],
    torque_idx: usize,
    regen_buf: [f32; SAMPLES],
    regen_idx: usize,
}

impl FilterState {
    pub const fn new() -> Self {
        Self {
            torque_buf: [0.0; SAMPLES],
            torque_idx: 0,
            regen_buf: [0.0; SAMPLES],
            regen_idx: 0,
        }
    }

    /// Store a torque sample and return the average of the buffer.
    fn push_torque(&mut self, sample: f32) -> f32 {
        self.torque_buf[self.torque_idx] = sample;
        self.torque_idx = (self.torque_idx + 1) % SAMPLES;
        self.torque_buf.iter().sum::<f32>() / SAMPLES as f32
    }

    /// Store a regen sample and return the average of the buffer.
    fn push_regen(&mut self, sample: f32) -> f32 {
        self.regen_buf[self.regen_idx] = sample;
        self.regen_idx = (self.regen_idx + 1) % SAMPLES;
        self.regen_buf.iter().sum::<f32>() / SAMPLES as f32
    }
}

fn send_drive_enable() {
    can::send_outgoing(
        cangen::DriveEnableCommand::new()
            .with_drive_enable(!cfg!(feature = "tsms_overide") as u8)
            .to_can_frame(),
    );
}

/// Shared filter state, initialized to zero.
static FILTER_STATE: BlockingMutex<ThreadModeRawMutex, RefCell<FilterState>> =
    BlockingMutex::new(RefCell::new(FilterState::new()));

/// Filter `torque` and send it to the motor controller as an AC current command.
/// A zero torque request bypasses the filter and is sent immediately.
pub fn set_torque(torque: Torque) {
    let tq = torque.get::<newton_meter>();
    let mut average = FILTER_STATE.lock(|f| f.borrow_mut().push_torque(tq));

    if tq == 0.0 {
        average = 0.0;
    }

    let ac_current = average / KT * 1.414; //1.414 is the sqrt of 2

    send_drive_enable();
    can::send_outgoing(
        cangen::AcCurrentCommand::new()
            .with_current_target_ac(ac_current)
            .to_can_frame(),
    );
}

/// Filter `regen` and send it to the motor controller as a brake current command.
pub fn set_regen(regen: ElectricCurrent) {
    let rg = regen.get::<ampere>();
    let average = FILTER_STATE.lock(|f| f.borrow_mut().push_regen(rg));

    send_drive_enable();
    can::send_outgoing(
        cangen::BrakeCurrentCommand::new()
            .with_brake_ac_current(average)
            .to_can_frame(),
    );
}

/// Shared DTI state, initialized to zero.
pub static DTI_STATE: BlockingMutex<ThreadModeRawMutex, RefCell<DtiState>> =
    BlockingMutex::new(RefCell::new(DtiState::new()));

pub fn get_rpm() -> AngularVelocity {
    DTI_STATE.lock(|s| s.borrow().rpm)
}

pub fn get_ac_current() -> ElectricCurrent {
    DTI_STATE.lock(|s| s.borrow().ac_current)
}

pub fn get_dc_current() -> ElectricCurrent {
    DTI_STATE.lock(|s| s.borrow().dc_current)
}

pub fn get_controller_temp() -> Temperature {
    DTI_STATE.lock(|s| s.borrow().controller_temp)
}

pub fn get_motor_temp() -> Temperature {
    DTI_STATE.lock(|s| s.borrow().motor_temp)
}

pub fn get_velocity() -> Velocity {
    let wheel_radius = Length::new::<inch>(TIRE_DIAMETER_INCHES / 2.0);
    wheel_radius * get_rpm() / GEAR_RATIO
}

pub fn set_rpm(rpm: AngularVelocity) {
    DTI_STATE.lock(|s| s.borrow_mut().rpm = rpm);
}

pub fn set_ac_current(ac_current: ElectricCurrent) {
    DTI_STATE.lock(|s| s.borrow_mut().ac_current = ac_current);
}

pub fn set_dc_current(dc_current: ElectricCurrent) {
    DTI_STATE.lock(|s| s.borrow_mut().dc_current = dc_current);
}

pub fn set_controller_temp(controller_temp: Temperature) {
    DTI_STATE.lock(|s| s.borrow_mut().controller_temp = controller_temp);
}

pub fn set_motor_temp(motor_temp: Temperature) {
    DTI_STATE.lock(|s| s.borrow_mut().motor_temp = motor_temp);
}
