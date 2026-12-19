//! Building blocks for controller programs, like the libraries real firmware uses.

use bevy::prelude::*;
use engine::prelude::*;
use serde::Deserialize;

/// Controller pins of one H-bridge channel (IN1/IN2/PWM style, e.g. TB6612FNG).
#[derive(Clone, Debug, Deserialize)]
pub struct HBridgePins {
    pub in1: String,
    pub in2: String,
    pub pwm: String,
    /// Swap direction, for a motor mounted mirrored.
    #[serde(default)]
    pub reversed: bool,
}

impl HBridgePins {
    /// `command` in [-1, 1]; 0 brakes. `max_duty` caps the PWM (e.g. to respect a motor's rating).
    pub fn write(&self, io: &mut McuIo, command: f32, max_duty: f32) {
        let command = if self.reversed { -command } else { command };
        let duty = command.abs().min(1.0) * max_duty;
        let forward = command >= 0.0;
        if duty == 0.0 {
            io.digital_write(&self.in1, true);
            io.digital_write(&self.in2, true);
        } else {
            io.digital_write(&self.in1, forward);
            io.digital_write(&self.in2, !forward);
        }
        io.pwm_write(&self.pwm, duty);
    }
}

/// Pins and limits for driving a differential-drive base.
#[derive(Clone, Debug, Deserialize)]
pub struct DrivePins {
    pub left: HBridgePins,
    pub right: HBridgePins,
    pub max_duty: f32,
    /// Soft start: seconds to ramp a side from 0 to full command. Geared motors on a light robot
    /// otherwise spin the wheels and flip the chassis with their reaction torque.
    #[serde(default)]
    pub ramp_s: f32,
    #[serde(skip)]
    commanded: [f32; 2],
}

impl DrivePins {
    /// Starts the next ramp from standstill. Call it from `Controller::reset`.
    pub fn reset(&mut self) {
        self.commanded = [0.0; 2];
    }

    /// Positive = forward for both sides, in [-1, 1].
    pub fn drive(&mut self, io: &mut McuIo, left: f32, right: f32) {
        let step = if self.ramp_s > 0.0 {
            io.dt_s / self.ramp_s
        } else {
            f32::INFINITY
        };
        for (current, target) in self.commanded.iter_mut().zip([left, right]) {
            *current += (target.clamp(-1.0, 1.0) - *current).clamp(-step, step);
        }
        self.left.write(io, self.commanded[0], self.max_duty);
        self.right.write(io, self.commanded[1], self.max_duty);
    }
}

/// Marks robots that [`KeyboardRadioPlugin`] steers.
#[derive(Component, Clone, Copy, Debug, Default)]
pub struct PlayerControlled;

/// Radio channels used by [`RadioDrive`].
pub const THROTTLE: usize = 0;
pub const STEER: usize = 1;
/// Above 0 switches the headlight on.
pub const HEADLIGHT: usize = 2;

/// Controller pin that switches a lamp.
#[derive(Clone, Debug, Deserialize)]
pub struct LightPin {
    pub pin: String,
    /// The lamp's driver lights it while the pin is low.
    #[serde(default)]
    pub active_low: bool,
}

impl LightPin {
    pub fn write(&self, io: &mut McuIo, on: bool) {
        io.digital_write(&self.pin, on != self.active_low);
    }
}

/// Drives from the throttle and steer channels ([`THROTTLE`], [`STEER`]) of a trained policy's
/// commands, sent by an onboard computer, and switches the headlight ([`HEADLIGHT`]). Stops when
/// they stop coming.
pub struct PolicyDrive {
    pub pins: DrivePins,
    /// Part name of the computer.
    pub computer: String,
    pub timeout_s: f32,
    /// Wheel command at full steer, to keep the robot from spinning faster than its tires hold.
    pub max_steer: f32,
    pub headlight: Option<LightPin>,
}

impl Controller for PolicyDrive {
    fn reset(&mut self) {
        self.pins.reset();
    }

    fn tick(&mut self, io: &mut McuIo) {
        let (throttle, steer, light) = match io.command(&self.computer) {
            Some((command, age_s)) if age_s <= self.timeout_s => (
                command[THROTTLE].clamp(-1.0, 1.0),
                command[STEER].clamp(-1.0, 1.0) * self.max_steer,
                command[HEADLIGHT] > 0.0,
            ),
            _ => (0.0, 0.0, false),
        };
        if let Some(headlight) = &self.headlight {
            headlight.write(io, light);
        }
        self.pins.drive(io, throttle + steer, throttle - steer);
    }
}

/// Drives from radio throttle/steer channels, like an RC receiver wired to the MCU.
pub struct RadioDrive {
    pub pins: DrivePins,
}

impl Controller for RadioDrive {
    fn reset(&mut self) {
        self.pins.reset();
    }

    fn tick(&mut self, io: &mut McuIo) {
        let throttle = io.radio(THROTTLE);
        let steer = io.radio(STEER);
        let left = (throttle + steer).clamp(-1.0, 1.0);
        let right = (throttle - steer).clamp(-1.0, 1.0);
        self.pins.drive(io, left, right);
    }
}

/// WASD / arrow keys set the throttle and steer radio channels of [`PlayerControlled`] robots.
pub struct KeyboardRadioPlugin;

impl Plugin for KeyboardRadioPlugin {
    fn build(&self, app: &mut App) {
        app.add_systems(Update, keyboard_radio);
    }
}

fn keyboard_radio(
    keys: Res<ButtonInput<KeyCode>>,
    mut radios: Query<&mut Radio, With<PlayerControlled>>,
) {
    let axis = |pos: [KeyCode; 2], neg: [KeyCode; 2]| {
        f32::from(keys.any_pressed(pos)) - f32::from(keys.any_pressed(neg))
    };
    let throttle = axis(
        [KeyCode::KeyW, KeyCode::ArrowUp],
        [KeyCode::KeyS, KeyCode::ArrowDown],
    );
    let steer = axis(
        [KeyCode::KeyD, KeyCode::ArrowRight],
        [KeyCode::KeyA, KeyCode::ArrowLeft],
    );
    for mut radio in &mut radios {
        radio.channels[THROTTLE] = throttle;
        radio.channels[STEER] = steer * 0.6;
    }
}

/// Demo firmware: drive forward, and turn in place while either range sensor sees something
/// closer than `stop_distance_m`.
pub struct AvoidObstacles {
    pub pins: DrivePins,
    pub sensors: Vec<String>,
    pub stop_distance_m: f32,
    pub speed: f32,
    turn_until_s: f32,
}

impl AvoidObstacles {
    pub fn new(pins: DrivePins, sensors: &[&str], stop_distance_m: f32) -> Self {
        Self {
            pins,
            sensors: sensors.iter().map(|s| s.to_string()).collect(),
            stop_distance_m,
            speed: 0.8,
            turn_until_s: 0.0,
        }
    }
}

impl Controller for AvoidObstacles {
    fn reset(&mut self) {
        self.pins.reset();
        self.turn_until_s = 0.0;
    }

    fn tick(&mut self, io: &mut McuIo) {
        let nearest = self
            .sensors
            .iter()
            .filter_map(|s| io.range_m(s))
            .fold(f32::INFINITY, f32::min);
        if nearest < self.stop_distance_m {
            self.turn_until_s = io.time_s + 0.3;
        }
        if io.time_s < self.turn_until_s {
            self.pins.drive(io, 0.6, -0.6);
        } else {
            self.pins.drive(io, self.speed, self.speed);
        }
    }
}
