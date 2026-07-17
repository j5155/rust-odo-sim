use std::time::Duration;
use nt_client::{Client, NTAddr, NewClientOptions};
use nt_client::data::{DataType, NetworkTableData};
use nt_client::math::{Pose2d, Pose3d, Quaternion, Rotation2d, Rotation3d, Translation2d, Translation3d};
use nt_client::protobuf::ProtobufData;
use tracing_subscriber::filter::LevelFilter;

// Publishes the pose3d schema every time, does not watch schemas
// Works fine

//#[tokio::main]
pub async fn main() {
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
}

fn setup(client: &Client) {
    let mut schema_manager = client.schema_manager();

    // cloned manager still shares the same internal schema map
    /*
    let watch_manager = schema_manager.clone();
    tokio::spawn(async move {
        // watch for schemas in `/.schema/`
        watch_manager.watch().await.unwrap()
    });

     */

    let pose_topic = client.topic("/posethreed");
    tokio::spawn(async move {
        tokio::time::sleep(Duration::from_secs(1)).await;
        schema_manager.publish_proto::<Pose3d>().await.unwrap();


        let publisher = pose_topic.publish(Default::default()).await.expect("can publish to topic");
        let pose = Pose3d {
            translation: Translation3d { x: 0.0, y: 0.0, z: 0.0 },
            rotation: Rotation3d { quaternion: Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 0.0} },
        };
        publisher.set_default(pose.into_protobuf_data()).await.expect("connection is still alive");


        loop {
            tokio::time::sleep(Duration::from_secs(1)).await;
            let pose = Pose3d {
                translation: Translation3d { x: 0.0, y: 0.0, z: 0.0 },
                rotation: Rotation3d { quaternion: Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 0.0} },
            };
            publisher.set(pose.into_protobuf_data()).await.expect("connection is still alive");
            println!("updated pose");
        }
    });
}