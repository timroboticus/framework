//! Robot-level API on top of `engine`: robots assembled from catalog parts and firmware building
//! blocks.

pub mod firmware;
pub mod jointed;
pub mod robot;

pub mod prelude {
    pub use crate::firmware::{
        AvoidObstacles, DrivePins, HBridgePins, HEADLIGHT, KeyboardRadioPlugin, LightPin,
        PlayerControlled, PolicyDrive, RadioDrive, STEER, THROTTLE,
    };
    pub use crate::jointed::{
        Actuator, DrivenJoint, JointedBuild, JointedDesign, Link, Meshes, SensorMount,
        build_jointed, spawn_jointed,
    };
    pub use crate::robot::{
        BaseDesign, Mount, RobotBuild, RobotDesign, WheelBase, build_robot, spawn_robot,
    };
}
