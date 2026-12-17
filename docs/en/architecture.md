# SLAM architecture

[简体中文](../cn/architecture.md) · [Repository home](../../README.md)

## Contents

1. [Mapping sequence](#1-mapping-sequence)
2. [Localization sequence](#2-localization-sequence)

## 1. Mapping sequence

```mermaid
sequenceDiagram
    participant A as Launch entry point
    box Upstream inputs
        participant L as Left camera
        participant R as Right camera
        participant D as Chest lidar
        participant I as Built-in lidar IMU
        participant T as Robot TF
    end
    box SLAM nodes
        participant B as Stereo bridge
        participant S as stereo_sync
        participant F as FAST-LIO2 and TF bridge
        participant M as RTAB-Map
        participant G as Grid saver
    end
    box Outputs
        participant O as Map files
        participant U as ROS 2 consumers
    end

    A->>A: Check the map path and battery threshold, reject an existing database
    A->>B: Start the stereo bridge
    A->>S: Start stereo synchronization
    A->>F: Start odometry and the TF bridge
    A->>M: Start in mapping mode
    opt Grid saving enabled
        A->>G: Start the grid saver
    end

    loop Process observations throughout mapping
        par Stereo observations
            L-->>B: Raw left images via Unix socket, CameraInfo via ROS 2
            R-->>B: Raw right images via Unix socket, CameraInfo via ROS 2
            B->>B: Rectify both images using camera calibration
            B-->>S: Publish rectified images and their CameraInfo
            S->>S: Pair left and right images by capture timestamp
            S-->>M: Publish stereo observations on /rgbd_image
        and Lidar odometry
            D-->>F: Lidar point clouds
            I-->>F: IMU data
            T-->>F: Lidar-to-body mounting TF
            F-->>M: Deskewed point cloud on /cloud_registered_body_zup
            F-->>M: Odometry TF (camera_init → body_zup)
            F-->>U: /Odometry and local TF
        end
        M->>M: Pair stereo observations and point clouds by nearby timestamps, look up the pose via TF
        M->>M: Generate the 2D grid from lidar point clouds
        opt Stereo features suggest a loop and geometric verification passes
            M->>M: Add the loop closure constraint and optimize the map
        end
        M-->>U: Publish the 2D grid on /rtabmap/map
        opt Grid saving enabled
            M-->>G: Update the 2D grid to be saved
        end
    end

    A-->>M: Shut down normally and close the database
    M-->>O: Leave the map database as .db
    opt Grid saving enabled and a grid was received
        A-->>G: Shut down normally
        G-->>O: Write the last grid as .pgm and .yaml
    end
    opt Prepare a reference point cloud for localization
        Note over O: After mapping exits, export .pcd from the same .db separately
    end
```

## 2. Localization sequence

```mermaid
sequenceDiagram
    participant A as Launch entry point
    box Upstream inputs
        participant O as Existing map files
        participant L as Left camera
        participant R as Right camera
        participant D as Chest lidar
        participant I as Built-in lidar IMU
        participant T as Robot TF
    end
    box SLAM nodes
        participant S as Stereo bridge and sync
        participant F as FAST-LIO2 and TF bridge
        participant P as BBS and PCD localization
        participant M as RTAB-Map
        participant H as Localization handoff bridge
    end
    participant U as ROS 2 consumers

    A->>A: Check the map path and battery threshold
    A->>S: Start the stereo bridge and sync node
    A->>F: Start odometry and the TF bridge
    A->>P: Start PCD localization and BBS if enabled
    A->>M: Start in localization mode
    A->>H: Start the handoff bridge
    O-->>P: Provide the reference point cloud .pcd
    O-->>M: Provide the map database .db used to export the PCD

    par Stereo observations
        L-->>S: Left images and CameraInfo
        R-->>S: Right images and CameraInfo
        S->>S: Load calibration, rectify, and pair images
        S-->>M: Synchronized stereo observations on /rgbd_image
    and Lidar odometry
        D-->>F: Lidar point clouds
        I-->>F: IMU data
        T-->>F: Lidar-to-body mounting TF
        F-->>M: Deskewed point clouds and odometry TF
        F-->>P: Current point clouds and TF
        F-->>U: /Odometry and local TF
    end

    P->>P: Match the reference point cloud and confirm the initial pose
    P-->>M: Publish /initialpose
    P-->>H: Publish /initialpose
    H-->>U: Provide localization TF during handoff
    M->>M: Match current observations against the existing map
    M-->>H: Provide a valid map to camera_init correction
    H->>H: Switch to RTAB-Map correction once handoff conditions are met
    M-->>U: Continue providing the map to camera_init TF
    H-->>U: Use that correction to continue publishing the map to base_footprint TF

    A-->>M: Shut down normally and close the database
```
