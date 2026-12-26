use core::fmt;
use kiss3d::glamx::Vec3;
use kiss3d::prelude as k3d;
use nalgebra::{self as na};
use std::fs::File;
use std::io::{BufRead, BufReader};
use srlam::io as srlam_io;
use srlam::core as srlam_core;
use srlam::draw as srlam_draw;



#[kiss3d::main]
async fn main() {
    let filepath = "resources/ch2/trajectory.txt";
    let trajectory = srlam_io::trajectory::read_trajectory(filepath);
    let normalized_trajectory = srlam_core::trajectory::translate_to_mean(&trajectory);

    let mut window = k3d::Window::new("Trajectory").await;
    // let mut camera = k3d::OrbitCamera3d::default();
    let mut camera = k3d::OrbitCamera3d::new(
        k3d::Vec3::new(0.0f32, 0.0, 2.0),
        k3d::Vec3::ZERO,
    );

    let mut scene = k3d::SceneNode3d::empty();
    window.set_background_color(k3d::WHITE);
    scene
        .add_light(k3d::Light::point(100.0))
        .set_position(k3d::Vec3::new(0.0, 0.0, 0.0));
    while window.render_3d(&mut scene, &mut camera).await {
        srlam_draw::trajectory::draw_poses(
            &mut window,
            &normalized_trajectory,
        );
        // window.draw_line(
        //     k3d::Vec3::ZERO,
        //     k3d::Vec3::X,
        //     k3d::RED,
        //     4.0,
        //     true,
        // );
        // window.draw_line(
        //     k3d::Vec3::ZERO,
        //     k3d::Vec3::Y,
        //     k3d::GREEN,
        //     4.0,
        //     true,
        // );
        // window.draw_line(
        //     k3d::Vec3::ZERO,
        //     k3d::Vec3::Z,
        //     k3d::BLUE,
        //     4.0,
        //     true,
        // );
    }
}
