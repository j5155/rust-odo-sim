pub mod pose2dnowatchtest;
pub mod pose2dwatchtest;
pub mod pose3dnowatchtest;

use std::time::Duration;
use nt_client::{Client, NTAddr, NewClientOptions};
use nt_client::data::{DataType, NetworkTableData};
use nt_client::math::{Pose2d, Pose3d, Quaternion, Rotation2d, Rotation3d, Translation2d, Translation3d};
use nt_client::protobuf::ProtobufData;
use nt_client::subscribe::ReceivedMessage;
use rapier2d_f64::prelude::*;
use tracing_subscriber::filter::LevelFilter;

#[tokio::main]
async fn main() {
    pose2dnowatchtest::main().await;
    /*
    tracing_subscriber::fmt()
        .with_max_level(LevelFilter::INFO)
        .init();

    let client = Client::new(NewClientOptions {
        // if connecting to a real robot, use `NTAddr::TeamNumber` instead.
        addr: NTAddr::Local,
        secure_port: None,
        ..Default::default()
    });

    client.connect_setup(setup).await.unwrap();

     */
}

fn setup(client: &Client) {
    let mut schema_manager = client.schema_manager();

    // cloned manager still shares the same internal schema map
    let watch_manager = schema_manager.clone();
    /*
    tokio::spawn(async move {
        // watch for schemas in `/.schema/`
        watch_manager.watch().await.unwrap()
    });

     */

    // subscribes to `/topic` and prints all changes to stdout
    // changes include the announcement of a topic, an updated value, and an unannouncement of a topic
    let sub_topic = client.topic("/topic");
    tokio::spawn(async move {
        let mut subscriber = sub_topic.subscribe(Default::default()).await.unwrap();

        loop {
            match subscriber.recv().await {
                Ok(ReceivedMessage::Announced(topic)) => println!("announced topic: {}", topic.name()),
                Ok(ReceivedMessage::Updated((topic, value))) => {
                    match topic.r#type() {
                        DataType::String => println!("topic {} updated to {}", topic.name(), String::from_value(value).expect("is a valid string")),
                        _ => eprintln!("not a string"),
                    }
                },
                Ok(ReceivedMessage::Unannounced { name, .. }) => {
                    println!("topic {name} unannounced");
                },
                Ok(ReceivedMessage::UpdateProperties(topic)) => {
                    println!("topic {} updated its properties to {:?}", topic.name(), topic.properties());
                }
                Err(err) => {
                    eprint!("{err:?}");
                    break;
                },
            }
        }
    });


    // publishes to `/counter` and increments its value by 1 every second
    let pub_topic = client.topic("/counter");
    tokio::spawn(async move {
        let publisher = pub_topic.publish::<u32>(Default::default()).await.expect("can publish to topic");
        let mut counter = 0;

        publisher.set_default(counter).await.expect("connection is still alive");


        loop {
            tokio::time::sleep(Duration::from_secs(1)).await;
            counter += 1;

            println!("updated counter to {counter}");
            publisher.set(counter).await.expect("connection is still alive");
        }
    });


    let height_topic = client.topic("/heightpose");
    tokio::spawn(async move {
        tokio::time::sleep(Duration::from_secs(1)).await;
        schema_manager.publish_proto::<Pose2d>().await.unwrap();
        const FPS: f64 = 1.0 / 10000.0;
        let mut rigid_body_set = RigidBodySet::new();
        let mut collider_set = ColliderSet::new();

        /* Create the ground. */
        let collider = ColliderBuilder::cuboid(100.0, 0.1).build();
        collider_set.insert(collider);

        /* Create the bouncing ball. */
        let rigid_body = RigidBodyBuilder::dynamic()
            .translation(Vector2::new(0.0, 10.0))
            .build();
        let collider = ColliderBuilder::ball(0.5).restitution(0.7).build();
        let ball_body_handle = rigid_body_set.insert(rigid_body);
        collider_set.insert_with_parent(collider, ball_body_handle, &mut rigid_body_set);

        /* Create other structures necessary for the simulation. */
        let gravity = Vector2::new(0.0, -9.81);
        let mut integration_parameters = IntegrationParameters::default();
        integration_parameters.dt = FPS;
        integration_parameters.num_solver_iterations = 10;
        let mut physics_pipeline = PhysicsPipeline::new();
        let mut island_manager = IslandManager::new();
        let mut broad_phase = DefaultBroadPhase::new();
        let mut narrow_phase = NarrowPhase::new();
        let mut impulse_joint_set = ImpulseJointSet::new();
        let mut multibody_joint_set = MultibodyJointSet::new();
        let mut ccd_solver = CCDSolver::new();
        let physics_hooks = ();
        let event_handler = ();

        let publisher = height_topic.publish(Default::default()).await.expect("can publish to topic");
        let pose = Pose2d {
            translation: Translation2d { x: 0.0, y: 0.0 },
            rotation: Rotation2d { value: 0.0},
        };
        publisher.set_default(pose.into_protobuf_data()).await.expect("connection is still alive");

        /* Run the game loop, stepping the simulation once per frame. */
        for i in 0..25000 {
            tokio::time::sleep(Duration::from_secs_f64(FPS)).await;

            physics_pipeline.step(
                gravity,
                &integration_parameters,
                &mut island_manager,
                &mut broad_phase,
                &mut narrow_phase,
                &mut rigid_body_set,
                &mut collider_set,
                &mut impulse_joint_set,
                &mut multibody_joint_set,
                &mut ccd_solver,
                &physics_hooks,
                &event_handler,
            );

            let ball_body = &rigid_body_set[ball_body_handle];
            if (i % 100) == 0 {
                let pose = Pose2d {
                    translation: Translation2d { x: 0.0, y: ball_body.translation().y },
                    rotation: Rotation2d { value: 0.0 },
                };
                publisher.set(pose.into_protobuf_data()).await.expect("connection is still alive");
                println!("Ball altitude: {}", ball_body.translation().y);
            }
        }
    });
}