use nalgebra::{Point3, Vector3};

use crate::{
    physics::{
        collisions::{FrictionSolveMethod, RigidBodyDescriptor, RigidBodyShape},
        tri_mesh::BoxShape,
    },
    renderer::{Renderer, UIElement},
    scenes::descriptor::SceneType,
};

use super::{Anchoring, ElasticMeshType, Scene, SceneDescriptor};

const SCENES_DESCRIPTORS: [SceneDescriptor; 9] = [
    SceneDescriptor {
        name: "Test Compression",
        description: "Test de la compression pour le neo-hookeen",
        time_step: 0.05,
        scene_type: SceneType::Elastic {
            mesh_type: ElasticMeshType::Box(4, 4, 4, 0.08),
            anchoring: Anchoring::Bottom(1e-9),
            show_compression: true,
        },
    },
    SceneDescriptor {
        name: "Test poutre",
        description: "Test de la d'une poutre avec des epingles sur sa face gauche",
        time_step: 0.05,
        scene_type: SceneType::Elastic {
            mesh_type: ElasticMeshType::Box(12, 3, 3, 0.08),
            anchoring: Anchoring::LeftFace(1e-9),
            show_compression: false,
        },
    },
    SceneDescriptor {
        name: "Test lapin",
        description: "C'est un joli lapin avec des epingles sous lui",
        time_step: 0.05,
        scene_type: SceneType::Elastic {
            mesh_type: ElasticMeshType::File("data/bunny_coarser.mesh"),
            anchoring: Anchoring::Bottom(0.06),
            show_compression: false,
        },
    },
    SceneDescriptor {
        name: "Test detection de collisions",
        description: "De jolies collisions entre une multitude d'objets differents",
        time_step: 0.05,
        scene_type: SceneType::CollisionDetections {
            n_bodies: 6,
            half_size: 2.5,
        },
    },
    SceneDescriptor {
        name: "Un corps rigide",
        description: "Scene de test pour un corps rigide",
        time_step: 0.005,
        scene_type: SceneType::Collisions {
            friction: 0.2,
            friction_solve_method: FrictionSolveMethod::CoupleFrictionAndNormal,
            bodies: &[RigidBodyDescriptor {
                shape: RigidBodyShape::Box(BoxShape {
                    center: Vector3::new(0.0, 0.0, 0.0),
                    size: Vector3::new(2.0, 1.2, 0.5),
                }),
                mass: 1.0,
                position: Point3::new(0.0, 1.0, 0.0),
                velocity: Vector3::new(0.0, 0.0, 0.0),
            }],
            floor_position: Point3::new(0.0, -1.0, 0.0),
            floor_normal: Vector3::new(0.0, 1.0, 0.0),
        },
    },
    SceneDescriptor {
        name: "Test Friction",
        description: "Scene pour tester la friction",
        time_step: 0.005,
        scene_type: SceneType::Collisions {
            friction: 0.2,
            friction_solve_method: FrictionSolveMethod::CoupleFrictionAndNormal,
            bodies: &[RigidBodyDescriptor {
                shape: RigidBodyShape::Box(BoxShape {
                    center: Vector3::new(0.0, 0.0, 0.0),
                    size: Vector3::new(2.0, 1.2, 0.5),
                }),
                mass: 1.0,
                position: Point3::new(0.0, 1.0, 0.0),
                velocity: Vector3::new(5.0, 0.0, 0.0),
            }],
            floor_position: Point3::new(0.0, -1.0, 0.0),
            floor_normal: Vector3::new(0.0, 1.0, 0.0),
        },
    },
    SceneDescriptor {
        name: "Test Friction Découplée",
        description: "Scene pour tester la friction",
        time_step: 0.005,
        scene_type: SceneType::Collisions {
            friction: 0.8,
            friction_solve_method: FrictionSolveMethod::DecoupleFrictionAndNormal,
            bodies: &[RigidBodyDescriptor {
                shape: RigidBodyShape::Box(BoxShape {
                    center: Vector3::new(0.0, 0.0, 0.0),
                    size: Vector3::new(2.0, 1.2, 0.5),
                }),
                mass: 1.0,
                position: Point3::new(0.0, 0.0, 0.0),
                velocity: Vector3::new(0.0, 0.0, 0.0),
            }],
            floor_position: Point3::new(0.0, -1.0, 0.0),
            floor_normal: Vector3::new(0.2588, 0.9659, 0.0),
        },
    },
    SceneDescriptor {
        name: "Test Friction Couplée",
        description: "Scene pour tester la friction",
        time_step: 0.005,
        scene_type: SceneType::Collisions {
            friction: 0.8,
            friction_solve_method: FrictionSolveMethod::CoupleFrictionAndNormal,
            bodies: &[RigidBodyDescriptor {
                shape: RigidBodyShape::Box(BoxShape {
                    center: Vector3::new(0.0, 0.0, 0.0),
                    size: Vector3::new(2.0, 1.2, 0.5),
                }),
                mass: 1.0,
                position: Point3::new(0.0, 0.0, 0.0),
                velocity: Vector3::new(0.0, 0.0, 0.0),
            }],
            floor_position: Point3::new(0.0, -1.0, 0.0),
            floor_normal: Vector3::new(0.2588, 0.9659, 0.0),
        },
    },
    SceneDescriptor {
        name: "Plusieurs boites empilees",
        description: "Scene de test pour plusieurs corps rigides",
        time_step: 0.005,
        scene_type: SceneType::Collisions {
            friction: 0.2,
            friction_solve_method: FrictionSolveMethod::CoupleFrictionAndNormal,
            bodies: &[
                RigidBodyDescriptor {
                    shape: RigidBodyShape::Box(BoxShape {
                        center: Vector3::new(0.0, 0.0, 0.0),
                        size: Vector3::new(1.0, 1.0, 1.0),
                    }),
                    mass: 1.0,
                    position: Point3::new(0.0, 0.0, 0.0),
                    velocity: Vector3::new(0.0, 0.0, 0.0),
                },
                RigidBodyDescriptor {
                    shape: RigidBodyShape::Box(BoxShape {
                        center: Vector3::new(0.0, 0.0, 0.0),
                        size: Vector3::new(1.0, 1.0, 1.0),
                    }),
                    mass: 1.0,
                    position: Point3::new(0.0, 2.0, 0.0),
                    velocity: Vector3::new(0.0, 0.0, 0.0),
                },
                RigidBodyDescriptor {
                    shape: RigidBodyShape::Box(BoxShape {
                        center: Vector3::new(0.0, 0.0, 0.0),
                        size: Vector3::new(1.0, 1.0, 1.0),
                    }),
                    mass: 1.0,
                    position: Point3::new(0.0, 4.0, 0.0),
                    velocity: Vector3::new(0.0, 0.0, 0.0),
                },
                RigidBodyDescriptor {
                    shape: RigidBodyShape::Box(BoxShape {
                        center: Vector3::new(0.0, 0.0, 0.0),
                        size: Vector3::new(1.0, 1.0, 1.0),
                    }),
                    mass: 1.0,
                    position: Point3::new(0.0, 6.0, 0.0),
                    velocity: Vector3::new(0.0, 0.0, 0.0),
                },
            ],
            floor_position: Point3::new(0.0, -1.0, 0.0),
            floor_normal: Vector3::new(0.0, 1.0, 0.0),
        },
    },
];

pub struct SceneManager {
    scene: Scene,
}

impl SceneManager {
    pub fn new(renderer: &Renderer) -> Self {
        let scene = Scene::new(&SCENES_DESCRIPTORS[0], &renderer);
        Self { scene }
    }

    pub fn change_scene(&mut self, descriptor: &'static SceneDescriptor, renderer: &Renderer) {
        self.scene.change_scene(descriptor, renderer);
    }

    pub fn update_scene(&mut self, renderer: &Renderer, delta_time: f64) {
        self.scene.update(renderer, delta_time);
    }

    pub fn scene_mut(&mut self) -> &mut Scene {
        &mut self.scene
    }
}

impl UIElement for SceneManager {
    fn ui(&mut self, ui: &mut egui::Ui, renderer: &Renderer) {
        egui::Window::new("Simulation").show(ui, |ui| {
            egui::ComboBox::from_label("Scene")
                .selected_text(self.scene.descriptor.name)
                .show_ui(ui, |ui| {
                    for scene_descriptor in &SCENES_DESCRIPTORS {
                        if ui.button(scene_descriptor.name).clicked() {
                            self.change_scene(scene_descriptor, renderer);
                        }
                    }
                });

            self.scene.ui(ui, renderer);
        });
    }
}
