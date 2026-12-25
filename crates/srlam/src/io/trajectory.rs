use std::fs::File;
use std::io::{BufRead, BufReader};
use nalgebra::{self as na};
use super::super::core::trajectory::{TimestampedRigid3D};


pub fn read_trajectory(filepath: &str) -> Vec<TimestampedRigid3D> {
    let file = File::open(filepath)
        .unwrap_or_else(|_| panic!("The filepath doesn't exist {filepath}"));
    let reader = BufReader::new(file);
    let mut trajectory: Vec<TimestampedRigid3D> = Vec::new();
    for line in reader.lines() {
        let line = line.expect("bad line");
        let nums: Vec<f64> = line
            .split_whitespace()
            .map(|s| s.parse::<f64>().unwrap())
            .collect();
        let q = na::UnitQuaternion::from_quaternion(na::Quaternion::new(
            nums[7] as f32,
            nums[4] as f32,
            nums[5] as f32,
            nums[6] as f32,
        ));
        let t = na::Translation3::new(
            nums[1] as f32,
            nums[2] as f32,
            nums[3] as f32,
        );
        let pose = na::Isometry3::from_parts(t, q);
        let timed_pose = TimestampedRigid3D::new(nums[0], pose);
        trajectory.push(timed_pose);
    }
    trajectory
}
