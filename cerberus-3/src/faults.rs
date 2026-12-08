//! Raise a fault from any task with `faults::trigger_fault(Fault::X)`. It never
//! blocks. Each trigger keeps the fault active for 5 s, so re-trigger it while the
//! condition persists. Critical faults (`CRITICAL_MASK`) put the car in Faulted
//! until all of them expire. Check state with `fault_active` or
//! `critical_fault_active`. `fault_task` sends the Faults frame on change and every 500 ms.

use crate::can;
use crate::statemachine::{self, set_ready_state};
use cangen::ToCanFrame;
use core::sync::atomic::{AtomicU32, Ordering};
use defmt::warn;
use embassy_futures::select::{Either3, select3};
use embassy_stm32::gpio::Output;
use embassy_sync::{blocking_mutex::raw::ThreadModeRawMutex, channel::Channel};
use embassy_time::{Duration, Instant, Ticker, Timer};
use strum::{EnumCount, FromRepr};

#[allow(non_camel_case_types)]
#[derive(Debug, PartialEq, Eq, Hash, Clone, Copy, FromRepr, EnumCount, defmt::Format)]
pub enum Fault {
    CAN_OUTGOING_FAULT = 0,
    CAN_INCOMING_FAULT,
    BMS_CAN_MONITOR_FAULT,
    LIGHTNING_CAN_MONITOR_FAULT,
    PRECHARGE_FLOATING_FAULT,
    MOTOR_TEMP_SENSOR_FAULT,

    ONBOARD_TEMP_FAULT,
    IMU_ACCEL_FAULT,
    IMU_GYRO_FAULT,
    BSPD_PREFAULT,
    ONBOARD_BRAKE_OPEN_CIRCUIT_FAULT,
    ONBOARD_ACCEL_OPEN_CIRCUIT_FAULT,
    ONBOARD_BRAKE_SHORT_CIRCUIT_FAULT,
    ONBOARD_ACCEL_SHORT_CIRCUIT_FAULT,
    ONBOARD_PEDAL_DIFFERENCE_FAULT,
    RTDS_FAULT,
    LV_LOW_VOLTAGE_FAULT,
    EFUSE_FAULT,
    ETHERNET_FAULT,
    // DO NOT ADD MORE THAN 32 FAULTS. THIS MUST FIT NEATLY IN A U32
}
const _: () = assert!(Fault::COUNT <= 32);

const FAULT_CHANNEL_SIZE: usize = 32;

/// Longest gap between Faults frames while the bitmap isn't changing.
const FAULT_FRAME_PERIOD: Duration = Duration::from_millis(500);

static ACTIVE_FAULTS: AtomicU32 = AtomicU32::new(0);
static INBOUND_FAULTS: Channel<ThreadModeRawMutex, Fault, FAULT_CHANNEL_SIZE> = Channel::new();

impl Fault {
    pub fn is_critical(&self) -> bool {
        self.as_bitmap_component() & Fault::CRITICAL_MASK != 0
    }

    fn as_bitmap_component(&self) -> u32 {
        1 << (*self as u32)
    }

    fn get_timeout(&self) -> Duration {
        // This should be made into a match if different faults are to get different timeouts
        Duration::from_millis(5000)
    }

    const CRITICAL_MASK: u32 = (1 << Fault::CAN_OUTGOING_FAULT as u32)
        | (1 << Fault::CAN_INCOMING_FAULT as u32)
        | (1 << Fault::BMS_CAN_MONITOR_FAULT as u32)
        | (1 << Fault::LIGHTNING_CAN_MONITOR_FAULT as u32)
        | (1 << Fault::PRECHARGE_FLOATING_FAULT as u32)
        | (1 << Fault::MOTOR_TEMP_SENSOR_FAULT as u32);
}

struct AllFaults {
    // A bitmap of faults s.t `1<<(fault as usize)` is the bit in question
    faults: u32,
    // expirations[fault] gives the deadline for the pertinent fault
    expirations: [Instant; Fault::COUNT],
}

impl AllFaults {
    pub fn new() -> Self {
        AllFaults {
            faults: 0x0,
            expirations: [Instant::MAX; Fault::COUNT],
        }
    }

    fn bitmap(&self) -> u32 {
        self.faults
    }

    fn get_fault(&self, fault: Fault) -> bool {
        self.faults & fault.as_bitmap_component() != 0
    }

    fn fault_present(&self) -> bool {
        self.faults != 0
    }

    fn critical_fault_present(&self) -> bool {
        self.faults & Fault::CRITICAL_MASK != 0
    }

    fn set_fault(&mut self, fault: Fault) {
        if fault.is_critical() {
            warn!("Critical fault triggered! {:?}", &fault);
        }
        self.faults |= fault.as_bitmap_component();
        self.expirations[fault as usize] = Instant::now() + fault.get_timeout();
    }

    fn reset_fault(&mut self, fault: Fault) {
        self.faults &= !fault.as_bitmap_component();
        self.expirations[fault as usize] = Instant::MAX;
    }

    fn as_can_frame(&self) -> cangen::Faults {
        cangen::Faults::new()
            .with_CAN_OUTGOING_FAULT(self.get_fault(Fault::CAN_OUTGOING_FAULT))
            .with_CAN_INCOMING_FAULT(self.get_fault(Fault::CAN_INCOMING_FAULT))
            .with_BMS_CAN_MONITOR_FAULT(self.get_fault(Fault::BMS_CAN_MONITOR_FAULT))
            .with_LIGHTNING_CAN_MONITOR_FAULT(self.get_fault(Fault::LIGHTNING_CAN_MONITOR_FAULT))
            .with_ONBOARD_TEMP_FAULT(self.get_fault(Fault::ONBOARD_TEMP_FAULT))
            .with_IMU_ACCEL_FAULT(self.get_fault(Fault::IMU_ACCEL_FAULT))
            .with_IMU_GYRO_FAULT(self.get_fault(Fault::IMU_GYRO_FAULT))
            .with_BSPD_PREFAULT(self.get_fault(Fault::BSPD_PREFAULT))
            .with_ONBOARD_BRAKE_OPEN_CIRCUIT_FAULT(
                self.get_fault(Fault::ONBOARD_BRAKE_OPEN_CIRCUIT_FAULT),
            )
            .with_ONBOARD_ACCEL_OPEN_CIRCUIT_FAULT(
                self.get_fault(Fault::ONBOARD_ACCEL_OPEN_CIRCUIT_FAULT),
            )
            .with_ONBOARD_BRAKE_SHORT_CIRCUIT_FAULT(
                self.get_fault(Fault::ONBOARD_BRAKE_SHORT_CIRCUIT_FAULT),
            )
            .with_ONBOARD_ACCEL_SHORT_CIRCUIT_FAULT(
                self.get_fault(Fault::ONBOARD_ACCEL_SHORT_CIRCUIT_FAULT),
            )
            .with_ONBOARD_PEDAL_DIFFERENCE_FAULT(
                self.get_fault(Fault::ONBOARD_PEDAL_DIFFERENCE_FAULT),
            )
            .with_RTDS_FAULT(self.get_fault(Fault::RTDS_FAULT))
            .with_LV_LOW_VOLTAGE_FAULT(self.get_fault(Fault::LV_LOW_VOLTAGE_FAULT))
            .with_PRECHARGE_FLOATING_FAULT(self.get_fault(Fault::PRECHARGE_FLOATING_FAULT))
            .with_EFUSE_FAULT(self.get_fault(Fault::EFUSE_FAULT))
            .with_ETHERNET_FAULT(self.get_fault(Fault::ETHERNET_FAULT))
    }

    pub fn reset_expired_faults(&mut self) {
        self.expirations
            .clone()
            .iter_mut()
            .enumerate()
            .for_each(|(id, deadline)| {
                if deadline <= &mut Instant::now()
                    && let Some(some_fault) = Fault::from_repr(id)
                {
                    self.reset_fault(some_fault);
                }
            })
    }
}

pub fn trigger_fault(fault: Fault) {
    if INBOUND_FAULTS.try_send(fault).is_err() {
        warn!("Couldn't send fault: {:?}", fault);
    }
}

pub fn fault_active(fault: Fault) -> bool {
    ACTIVE_FAULTS.load(Ordering::Relaxed) & fault.as_bitmap_component() != 0
}

pub fn critical_fault_active() -> bool {
    ACTIVE_FAULTS.load(Ordering::Relaxed) & Fault::CRITICAL_MASK != 0
}

/// Setting the pin to HIGH indicates that there is no fault.
/// Setting the pin to LOW indicates that there is a fault.
/// The pin has a default state of HIGH (i.e. no fault).
pub fn set_mcu_fault(pin: &mut Output<'static>, faulted: bool) {
    if faulted {
        pin.set_low();
    } else {
        pin.set_high();
    }
}

/// To trigger a fault, simply append it to the channel and the task takes care of the rest
#[embassy_executor::task]
pub async fn fault_task() {
    let mut faults = AllFaults::new();

    let mut last_sent_bitmap: u32 = 0;
    let mut ticker = Ticker::every(FAULT_FRAME_PERIOD);

    loop {
        let deadline = faults.expirations.iter().min().unwrap_or(&Instant::MAX);

        let heartbeat = match select3(
            Timer::at(*deadline),
            INBOUND_FAULTS.receive(),
            ticker.next(),
        )
        .await
        {
            Either3::First(_) => {
                let prev_critical = faults.critical_fault_present();
                faults.reset_expired_faults();
                if prev_critical && !faults.critical_fault_present() {
                    set_ready_state().await;
                }
                false
            }
            Either3::Second(new_fault) => {
                faults.set_fault(new_fault);
                if faults.critical_fault_present()
                    && statemachine::get_func_state() != statemachine::FuncState::Faulted
                {
                    ACTIVE_FAULTS.store(faults.bitmap(), Ordering::Relaxed);
                    statemachine::set_fault_state().await;
                }
                false
            }
            Either3::Third(_) => true,
        };

        let bitmap = faults.bitmap();
        ACTIVE_FAULTS.store(faults.bitmap(), Ordering::Relaxed);

        if heartbeat || bitmap != last_sent_bitmap {
            can::send_outgoing(faults.as_can_frame().to_can_frame());
            last_sent_bitmap = bitmap;
            ticker.reset();
        }
    }
}
