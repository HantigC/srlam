use core::fmt;
use nalgebra::{self as na};
use sophus_autodiff::linalg::{self as slinalg, IsVector};
use sophus_autodiff::params::HasParams;
use sophus_lie::{self as slie};
#[derive(Debug)]
pub struct TimestampedRigid3D {
    pub timestamp: f64,
    pub pose: na::Isometry3<f32>,
}

impl TimestampedRigid3D {
    pub fn new(
        timestamp: f64,
        pose: na::Isometry3<f32>,
    ) -> Self {
        Self { timestamp, pose }
    }
}

impl fmt::Display for TimestampedRigid3D {
    fn fmt(
        &self,
        f: &mut std::fmt::Formatter<'_>,
    ) -> std::fmt::Result {
        write!(
            f,
            "time={}, pose={}",
            self.timestamp, self.pose
        )
    }
}

pub fn mean_translation(poses: &Vec<TimestampedRigid3D>) -> na::Vector3<f32> {
    let mut mean_translation = na::Vector3::<f32>::new(0.0, 0.0, 0.0);
    for pose in poses.iter() {
        mean_translation = mean_translation + pose.pose.translation.vector;
    }
    mean_translation = mean_translation / poses.len() as f32;
    mean_translation
}

pub fn translate_to_mean(poses: &Vec<TimestampedRigid3D>) -> Vec<TimestampedRigid3D> {
    let mean_translation = mean_translation(poses);
    translate_to(poses, mean_translation)
}

pub fn translate_to(
    poses: &Vec<TimestampedRigid3D>,
    total_translation: na::Vector3<f32>,
) -> Vec<TimestampedRigid3D> {
    let mut normalized_poses = Vec::<TimestampedRigid3D>::new();

    for pose in poses.iter() {
        let new_t = na::Translation3::new(
            pose.pose.translation.x - total_translation.x,
            pose.pose.translation.y - total_translation.y,
            pose.pose.translation.z - total_translation.z,
        );
        normalized_poses.push(TimestampedRigid3D::new(
            pose.timestamp,
            na::Isometry3::from_parts(new_t, pose.pose.rotation),
        ));
    }
    normalized_poses
}

pub fn to_sophus(value: &na::Isometry3<f32>) -> slie::Isometry3F64 {
    let rotation = slie::Rotation3F64::from_params(slinalg::VecF64::from_array([
        value.rotation.scalar() as f64,
        value.rotation.imag().x as f64,
        value.rotation.imag().y as f64,
        value.rotation.imag().z as f64,
    ]));

    let translation = slinalg::VecF64::<3>::new(
        value.translation.vector.x as f64,
        value.translation.vector.y as f64,
        value.translation.vector.z as f64,
    );
    slie::Isometry3F64::from_rotation_and_translation(rotation, translation)
}

impl From<&TimestampedRigid3D> for slie::Isometry3F64 {
    fn from(value: &TimestampedRigid3D) -> Self {
        to_sophus(&value.pose)
    }
}

pub fn rmse(
    st_poses: &Vec<TimestampedRigid3D>,
    nd_poses: &Vec<TimestampedRigid3D>,
) -> Option<f64> {
    if st_poses.len() != nd_poses.len() {
        return None;
    }
    let mut rmse_acc: f64 = 0.0f64;

    for i in 0..st_poses.len() {
        let st_pose = slie::Isometry3F64::from(&st_poses[i]);
        let nd_pose = slie::Isometry3F64::from(&nd_poses[i]);
        let error = (st_pose.inverse() * nd_pose).log().norm();
        rmse_acc = rmse_acc + error * error;
    }
    Some(rmse_acc / st_poses.len() as f64)
}
