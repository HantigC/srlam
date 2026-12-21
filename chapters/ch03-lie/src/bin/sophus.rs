use core::f32;
use core::f64;

use sophus::lie as lie;
use sophus::nalgebra as sona;
use sophus::tensor as sot;

fn main() {
    let axis = sona::Vector3::y_axis();
    let rot = sona::Rotation3::from_axis_angle(&axis, f32::consts::FRAC_PI_4);
    let rot_matrix = rot.matrix();
    let world_from_foo_rotation = lie::Rotation3F64::rot_z(f64::consts::FRAC_PI_2);
    let R = world_from_foo_rotation.matrix();

}
