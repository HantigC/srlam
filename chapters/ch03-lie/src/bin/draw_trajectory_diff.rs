use kiss3d::prelude as k3d;
use srlam::core as srlam_core;
use srlam::draw as srlam_draw;
use srlam::io as srlam_io;

#[kiss3d::main]
async fn main() {
    let estimated_trajectory =
        srlam_io::trajectory::read_trajectory("resources/ch3/estimated.txt");
    let groundtruth_trajectory =
        srlam_io::trajectory::read_trajectory("resources/ch3/groundtruth.txt");

    let mean_translation =
        srlam_core::trajectory::mean_translation(&estimated_trajectory);
    let translated_estimated_trajectory = srlam_core::trajectory::translate_to(
        &estimated_trajectory,
        mean_translation,
    );

    let translated_groundtruth_trajectory = srlam_core::trajectory::translate_to(
        &groundtruth_trajectory,
        mean_translation,
    );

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
    let rmse = srlam_core::trajectory::rmse(
        &estimated_trajectory,
        &groundtruth_trajectory,
    ).unwrap();
    println!("RMSE={}", rmse);
    while window.render_3d(&mut scene, &mut camera).await {
        srlam_draw::trajectory::draw_poses_colored(
            &mut window,
            &translated_estimated_trajectory,
            k3d::MAGENTA,
            k3d::MAGENTA,
        );
        srlam_draw::trajectory::draw_poses_colored(
            &mut window,
            &translated_groundtruth_trajectory,
            k3d::YELLOW,
            k3d::YELLOW,
        );
    }
}
