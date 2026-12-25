use nalgebra::{self as na};
use core::fmt;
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

pub fn mean_translation(poses: &Vec<TimestampedRigid3D>) -> na::Vector3::<f32> {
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

pub fn translate_to(poses: &Vec<TimestampedRigid3D>, total_translation: na::Vector3::<f32>) -> Vec<TimestampedRigid3D> {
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