//! Robot-level API on top of `engine`: robots assembled from catalog parts and firmware building
//! blocks.

pub mod check;
pub mod firmware;
pub mod jointed;
pub mod robot;
pub mod robots;
pub mod roles;
pub mod spread;
mod support;
pub mod variants;

pub mod prelude {
    pub use crate::firmware::{
        AvoidObstacles, DrivePins, HBridgePins, HEADLIGHT, KeyboardRadioPlugin, LightPin,
        PlayerControlled, PolicyDrive, RadioDrive, STEER, THROTTLE,
    };
    pub use crate::jointed::{
        Actuator, Addition, DrivenJoint, JointedBuild, JointedDesign, Link, Meshes, PEAK_CHANNEL,
        Place, Posture, SensorMount, Servo, build_jointed, build_plain, spawn_jointed, spawn_posed,
    };
    pub use crate::robot::{
        BaseDesign, Mount, RobotBuild, RobotDesign, WheelBase, build_robot, spawn_robot,
    };
    pub use crate::roles::{Hand, Roles, Width};
    pub use crate::spread::{BuildSpread, JointSpread, ShapeSpread};
}
