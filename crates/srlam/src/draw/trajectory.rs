use super::super::core::trajectory::TimestampedRigid3D;
use kiss3d::glamx::Vec3;
use kiss3d::prelude as k3d;
use nalgebra::{self as na};

fn compute_perpendicular(vec: &k3d::Vec3) -> k3d::Vec3 {
    let mut perpendicular: Vec3 = vec.cross(k3d::Vec3::Y);
    let mut angle_between = vec.angle_between(k3d::Vec3::Y);
    for v in [k3d::Vec3::X, k3d::Vec3::Z] {
        let current_angle = vec.angle_between(v);
        if angle_between < current_angle {
            angle_between = current_angle;
            perpendicular = vec.cross(v);
        }
    }
    perpendicular
}

pub fn draw_arrow<'a>(
    window: &'a mut k3d::Window,
    start_vec: k3d::Vec3,
    end_vec: k3d::Vec3,
    heads_no: u8,
    head_length_percentage: f32,
    head_spread_percentage: f32,
    head_color: k3d::Color,
    tail_color: k3d::Color,
) -> &'a k3d::Window {
    let dir = end_vec - start_vec;
    let normalized_dir = dir.normalize();
    let perpendicular = compute_perpendicular(&normalized_dir) * head_spread_percentage;
    let radians_step = (360.0f32 / heads_no as f32).to_radians();
    let head_perpendicular = perpendicular;
    let mut acc_angle_radians = 0.0f32;
    let scaled_dir = (1.0f32 - head_length_percentage) * dir;

    window.draw_line(
        start_vec, end_vec, tail_color, 4.0, true,
    );
    for _ in 0..heads_no {
        let rotation = k3d::Rot3::from_axis_angle(
            normalized_dir,
            acc_angle_radians,
        );
        let rotated_perpendicular = rotation * head_perpendicular;
        let v = start_vec + scaled_dir + rotated_perpendicular;
        window.draw_line(
            v, end_vec, head_color, 4.0, true,
        );
        acc_angle_radians = acc_angle_radians + radians_step;
    }
    window
}
pub fn draw_pose<'a, 'b>(
    window: &'a mut k3d::Window,
    timed_pose: &'b TimestampedRigid3D,
) -> &'a k3d::Window {
    let xaxis = na::Point3::new(0.05, 0.0, 0.0);
    let yaxis = na::Point3::new(0.0, 0.05, 0.0);
    let zaxis = na::Point3::new(0.0, 0.0, 0.05);

    let w_t = timed_pose.pose.translation;
    let w_xaxis = timed_pose.pose * xaxis;
    let w_yaxis = timed_pose.pose * yaxis;
    let w_zaxis = timed_pose.pose * zaxis;
    window.draw_line(
        k3d::Vec3::new(w_t.x, w_t.y, w_t.z),
        k3d::Vec3::new(
            w_xaxis.x, w_xaxis.y, w_xaxis.z,
        ),
        k3d::RED,
        4.0,
        true,
    );
    window.draw_line(
        k3d::Vec3::new(w_t.x, w_t.y, w_t.z),
        k3d::Vec3::new(
            w_yaxis.x, w_yaxis.y, w_yaxis.z,
        ),
        k3d::GREEN,
        4.0,
        true,
    );
    window.draw_line(
        k3d::Vec3::new(w_t.x, w_t.y, w_t.z),
        k3d::Vec3::new(
            w_zaxis.x, w_zaxis.y, w_zaxis.z,
        ),
        k3d::BLUE,
        4.0,
        true,
    );
    window
}

pub fn draw_poses<'a, 'b>(
    window: &'a mut k3d::Window,
    timed_poses: &'b Vec<TimestampedRigid3D>,
) -> &'a k3d::Window {
    draw_poses_colored(window, timed_poses, k3d::BLACK, k3d::MAGENTA)
}

pub fn draw_poses_colored<'a, 'b>(
    window: &'a mut k3d::Window,
    timed_poses: &'b Vec<TimestampedRigid3D>,
    link_color: k3d::Color,
    arrow_color: k3d::Color,
) -> &'a k3d::Window {
    let mut prev_pose = &timed_poses[0];
    draw_pose(window, &timed_poses[0]);

    for timed_pose in timed_poses[1..].iter() {
        draw_pose(window, timed_pose);
        draw_arrow(
            window,
            k3d::Vec3::new(
                prev_pose.pose.translation.x,
                prev_pose.pose.translation.y,
                prev_pose.pose.translation.z,
            ),
            k3d::Vec3::new(
                timed_pose.pose.translation.x,
                timed_pose.pose.translation.y,
                timed_pose.pose.translation.z,
            ),
            12,
            0.45f32,
            0.01f32,
            arrow_color,
            link_color,
        );
        prev_pose = timed_pose;
    }
    let first_pose = &timed_poses[0];
    let last_pose = &timed_poses[timed_poses.len() - 1];
    window.draw_point(
        k3d::Vec3::new(
            first_pose.pose.translation.x,
            first_pose.pose.translation.y,
            first_pose.pose.translation.z,
        ),
        k3d::GREEN,
        30.0,
    );
    window.draw_point(
        k3d::Vec3::new(
            last_pose.pose.translation.x,
            last_pose.pose.translation.y,
            last_pose.pose.translation.z,
        ),
        k3d::RED,
        30.0,
    );
    window
}
