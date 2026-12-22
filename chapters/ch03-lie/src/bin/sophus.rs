use core::f32;
use core::f64;

use sophus::lie as lie;
use sophus::nalgebra as sona;
use sophus::tensor as sot;
use sophus_lie;
use sophus::autodiff::linalg::VecF64;
use sophus_lie::IsLieGroupImpl;

use sophus_lie::{
    IsAffineGroup,
    Isometry3,
    Isometry3F64,
    Rotation3,
    Rotation3F64
};


fn main() {
    let axis = sona::Vector3::y_axis();
    let rot = sona::Rotation3::from_axis_angle(&axis, f32::consts::FRAC_PI_4);
    let rot_matrix = rot.matrix();
    let rot_axis = VecF64::<3>::new(0.0, 0.0, 0.0);
    let omega = VecF64::<3>::new(0.0, 0.0, std::f64::consts::FRAC_PI_2);
    let rotation = Rotation3F64::exp(omega);
    println!("rotation is {}", rotation);
    println!("rotation matrix is {}", rotation.matrix());
    let rigid = Isometry3F64::from_rotation_and_translation(
        Rotation3F64::exp(VecF64::<3>::new(-0.4228, -0.0738, 0.0634)),
        VecF64::<3>::new(3.151, -13.113, -12.191),

    );

    let rigid_update = Isometry3F64::from_rotation(
        Rotation3F64::exp(VecF64::<3>::new(-0.4228, -0.0738, 0.0634)),
    );
    
    println!("rigid3d is {}", rigid);
    println!("rigid3d matrix is {}", rigid.matrix());
    let rigid_vector = rigid.log();
    let rotation_matrix = rotation.matrix();
    println!("rigid3d vector is {}", rigid_vector);

    let update_vec = VecF64::<3>::new(0.0, 0.0, 1e-4);
    let rotation_updated = Rotation3F64::exp(update_vec) * rotation;
    print!("rotation updated is {}", rotation_updated);
    print!("rotation matrix updated is {}", rotation_updated.matrix());

    let rigid_update_vector = VecF64::<6>::new(1e-4, 0.0, 0.0, 0.0, 0.0, 0.0);
    let updated_rigid = Isometry3F64::exp(rigid_update_vector) * rigid;
    print!("rigid updated is {}", updated_rigid);
    print!("rigid matrix updated is {}", updated_rigid.matrix());


    let world_from_foo_rotation = lie::Rotation3F64::rot_z(f64::consts::FRAC_PI_2);
    let R = world_from_foo_rotation.matrix();

}
