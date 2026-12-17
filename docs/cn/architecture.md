# SLAM 架构说明

[English](../en/architecture.md) · [仓库首页](../../README-cn.md)

## 目录

1. [建图时序](#1-建图时序)
2. [定位时序](#2-定位时序)

## 1. 建图时序

```mermaid
sequenceDiagram
    participant A as 启动入口
    box 上游输入
        participant L as 左目相机
        participant R as 右目相机
        participant D as 胸前雷达
        participant I as 雷达内置 IMU
        participant T as 机器人 TF
    end
    box SLAM 节点
        participant B as 双目桥
        participant S as stereo_sync
        participant F as FAST-LIO2 与 TF 桥
        participant M as RTAB-Map
        participant G as 栅格保存器
    end
    box 输出
        participant O as 地图文件
        participant U as ROS 2 下游
    end

    A->>A: 检查地图路径与电量门槛，不覆盖已有数据库
    A->>B: 启动双目桥
    A->>S: 启动双目同步节点
    A->>F: 启动里程计和 TF 桥
    A->>M: 以建图模式启动
    opt 启用栅格保存
        A->>G: 启动栅格保存器
    end

    loop 建图期间持续处理
        par 双目观测
            L-->>B: 左目原图经 Unix socket，CameraInfo 经 ROS 2
            R-->>B: 右目原图经 Unix socket，CameraInfo 经 ROS 2
            B->>B: 使用相机标定参数校正左右图
            B-->>S: 发布校正后的左右图及对应 CameraInfo
            S->>S: 按采集时间戳配对左右图
            S-->>M: 发布双目观测 /rgbd_image
        and 雷达里程计
            D-->>F: 雷达点云
            I-->>F: IMU 数据
            T-->>F: 雷达到机身的安装 TF
            F-->>M: 去畸变点云 /cloud_registered_body_zup
            F-->>M: 里程计 TF（camera_init → body_zup）
            F-->>U: /Odometry 和局部 TF
        end
        M->>M: 按接近的时间戳配对双目观测与点云，通过 TF 获取位姿
        M->>M: 用雷达点云生成二维栅格
        opt 双目特征找到回环候选且几何匹配通过
            M->>M: 加入回环约束，优化地图
        end
        M-->>U: 发布二维栅格 /rtabmap/map
        opt 启用栅格保存
            M-->>G: 更新待保存的二维栅格
        end
    end

    A-->>M: 正常退出并关闭数据库
    M-->>O: 留下地图数据库 .db
    opt 已启用保存且收到栅格
        A-->>G: 正常退出
        G-->>O: 写入最后一帧 .pgm 和 .yaml
    end
    opt 需要为定位准备参考点云
        Note over O: 建图退出后，另行从同一份 .db 导出 .pcd
    end
```

## 2. 定位时序

```mermaid
sequenceDiagram
    participant A as 启动入口
    box 上游输入
        participant O as 已有地图文件
        participant L as 左目相机
        participant R as 右目相机
        participant D as 胸前雷达
        participant I as 雷达内置 IMU
        participant T as 机器人 TF
    end
    box SLAM 节点
        participant S as 双目桥与同步节点
        participant F as FAST-LIO2 与 TF 桥
        participant P as BBS 与 PCD 定位
        participant M as RTAB-Map
        participant H as 定位交接桥
    end
    participant U as ROS 2 下游

    A->>A: 检查地图路径与电量门槛
    A->>S: 启动双目桥和同步节点
    A->>F: 启动里程计和 TF 桥
    A->>P: 启动 PCD 定位及启用的 BBS
    A->>M: 以定位模式启动
    A->>H: 启动定位交接桥
    O-->>P: 提供参考点云 .pcd
    O-->>M: 提供与 PCD 同源的地图数据库 .db

    par 双目观测
        L-->>S: 左目图像与 CameraInfo
        R-->>S: 右目图像与 CameraInfo
        S->>S: 获取标定参数，校正并配对
        S-->>M: 同步双目观测 /rgbd_image
    and 雷达里程计
        D-->>F: 雷达点云
        I-->>F: IMU 数据
        T-->>F: 雷达到机身的安装 TF
        F-->>M: 去畸变点云与里程计 TF
        F-->>P: 当前点云与 TF
        F-->>U: /Odometry 和局部 TF
    end

    P->>P: 匹配参考点云，确认初始位姿
    P-->>M: 发布 /initialpose
    P-->>H: 发布 /initialpose
    H-->>U: 提供交接期间的定位 TF
    M->>M: 用当前观测匹配已有地图
    M-->>H: 提供有效的 map 到 camera_init 校正
    H->>H: 满足交接条件后改用 RTAB-Map 的校正
    M-->>U: 持续提供 map 到 camera_init 的 TF
    H-->>U: 依据校正持续发布 map 到 base_footprint 的 TF

    A-->>M: 正常退出并关闭数据库
```
