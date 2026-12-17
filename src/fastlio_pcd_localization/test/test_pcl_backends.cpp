#include <filesystem>
#include <fstream>
#include <string>

#include <gtest/gtest.h>
#include <unistd.h>
#include <pcl/common/transforms.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include "fastlio_pcd_localization/initial_scan_assembler.hpp"
#include "fastlio_pcd_localization/pcl_backends.hpp"

namespace fl = fastlio_pcd_localization;
using Cloud = pcl::PointCloud<pcl::PointXYZ>;

static Cloud::Ptr scene() {
  Cloud::Ptr cloud(new Cloud);
  for (int a = -20; a <= 20; ++a) {
    for (int b = -20; b <= 20; ++b) {
      const float x = 0.2F * a;
      const float y = 0.2F * b;
      cloud->emplace_back(x, y, -1.0F);
      cloud->emplace_back(5.0F, x, y * 0.5F + 1.0F);
      cloud->emplace_back(x, 4.0F, y * 0.4F + 0.5F);
    }
  }
  cloud->width = cloud->size();
  cloud->height = 1;
  return cloud;
}

static sensor_msgs::msg::PointCloud2 scanMessage(
    const Cloud& cloud, std::int32_t seconds) {
  sensor_msgs::msg::PointCloud2 message;
  pcl::toROSMsg(cloud, message);
  message.header.frame_id = "body_zup";
  message.header.stamp.sec = seconds;
  return message;
}

static fl::Pose pose2d(double x, double y, double yaw) {
  fl::Pose pose = fl::Pose::Identity();
  pose.translation() = Eigen::Vector3d(x, y, 0.0);
  pose.linear() =
      Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return pose;
}

TEST(PclRegistrationBackend, PointToPlaneRecoversLocalPose) {
  const Cloud::Ptr target = scene();
  fl::Pose truth = fl::Pose::Identity();
  truth.translation() = Eigen::Vector3d(0.30, -0.20, 0.0);
  truth.linear() = Eigen::AngleAxisd(
      0.05, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  Cloud source;
  pcl::transformPointCloud(*target, source, truth.inverse().matrix().cast<float>());
  sensor_msgs::msg::PointCloud2 source_message;
  sensor_msgs::msg::PointCloud2 target_message;
  pcl::toROSMsg(source, source_message);
  pcl::toROSMsg(*target, target_message);
  fl::Pose initial = fl::Pose::Identity();
  initial.translation() = Eigen::Vector3d(0.25, -0.15, 0.0);
  initial.linear() = Eigen::AngleAxisd(
      0.04, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  fl::PclRegistrationBackend backend;
  const auto result = backend.align(source_message, target_message, initial);
  EXPECT_TRUE(result.converged);
  EXPECT_GT(result.inlier_ratio, 0.85);
  EXPECT_LT((result.pose_map_body.translation() - truth.translation()).norm(), 0.08);
  EXPECT_LT(std::abs(fl::Pose(result.pose_map_body).linear()(0, 0) -
                     truth.linear()(0, 0)), 0.03);
  EXPECT_TRUE(std::isfinite(result.planar_condition_score));
  EXPECT_GT(result.planar_lambda_min, 0.0);
  EXPECT_EQ(result.correspondences, result.inliers);
}

TEST(PclRegistrationBackend, Se2DoesNotChangeZRollOrPitch) {
  const Cloud::Ptr target = scene();
  fl::Pose truth = fl::Pose::Identity();
  truth.translation() = Eigen::Vector3d(0.30, -0.20, 0.40);
  truth.linear() =
      Eigen::AngleAxisd(0.05, Eigen::Vector3d::UnitZ()).toRotationMatrix() *
      Eigen::AngleAxisd(-0.07, Eigen::Vector3d::UnitY()).toRotationMatrix() *
      Eigen::AngleAxisd(0.10, Eigen::Vector3d::UnitX()).toRotationMatrix();
  Cloud source;
  pcl::transformPointCloud(*target, source, truth.inverse().matrix().cast<float>());
  sensor_msgs::msg::PointCloud2 source_message;
  sensor_msgs::msg::PointCloud2 target_message;
  pcl::toROSMsg(source, source_message);
  pcl::toROSMsg(*target, target_message);
  fl::Pose initial = truth;
  initial.translation().x() = 0.24;
  initial.translation().y() = -0.14;
  initial.linear() =
      Eigen::AngleAxisd(0.04, Eigen::Vector3d::UnitZ()).toRotationMatrix() *
      Eigen::AngleAxisd(-0.07, Eigen::Vector3d::UnitY()).toRotationMatrix() *
      Eigen::AngleAxisd(0.10, Eigen::Vector3d::UnitX()).toRotationMatrix();
  fl::PclRegistrationBackend backend;
  const auto result = backend.align(source_message, target_message, initial);
  ASSERT_TRUE(result.converged);
  EXPECT_NEAR(result.pose_map_body.translation().z(),
              initial.translation().z(), 1e-9);
  const Eigen::Matrix3d yaw_only =
      result.pose_map_body.linear() * initial.linear().transpose();
  EXPECT_NEAR(yaw_only(2, 0), 0.0, 1e-6);
  EXPECT_NEAR(yaw_only(2, 1), 0.0, 1e-6);
  EXPECT_NEAR(yaw_only(0, 2), 0.0, 1e-6);
  EXPECT_NEAR(yaw_only(1, 2), 0.0, 1e-6);
  EXPECT_NEAR(yaw_only(2, 2), 1.0, 1e-6);
}

TEST(InitialScanAssembler, RepeatedYawDoesNotIncreaseCoverage) {
  Cloud cloud;
  cloud.emplace_back(2.0F, 0.0F, 0.0F);
  fl::InitialAssemblyConfig config;
  config.voxel_size = 0.01;
  config.min_points = 1;
  fl::InitialScanAssembler assembler(config);
  auto first = scanMessage(cloud, 1);
  auto second = scanMessage(cloud, 2);
  EXPECT_EQ(assembler.add(first, pose2d(0.0, 0.0, 0.0), 1000000000LL),
            fl::AssemblyAddResult::ADDED);
  EXPECT_EQ(assembler.add(second, pose2d(0.0, 0.0, 0.05), 2000000000LL),
            fl::AssemblyAddResult::SKIPPED_DUPLICATE_YAW);
  EXPECT_EQ(assembler.status().accumulated_frames, 1U);
  EXPECT_NEAR(assembler.status().yaw_coverage_rad, 0.0, 1e-12);
}

TEST(InitialScanAssembler, YawToleranceMakesNinetyDegreeWindowReady) {
  Cloud cloud;
  cloud.emplace_back(2.0F, 0.0F, 0.0F);
  fl::InitialAssemblyConfig config;
  config.voxel_size = 0.01;
  config.min_points = 1;
  config.required_yaw_rad = M_PI / 2.0;
  config.yaw_tolerance_rad = 5.0 * M_PI / 180.0;
  config.frame_yaw_step_rad = 1.0 * M_PI / 180.0;
  fl::InitialScanAssembler assembler(config);
  ASSERT_EQ(assembler.add(scanMessage(cloud, 1), pose2d(0.0, 0.0, 0.0),
                          1000000000LL), fl::AssemblyAddResult::ADDED);
  ASSERT_EQ(assembler.add(scanMessage(cloud, 2),
                          pose2d(0.0, 0.0, 85.0 * M_PI / 180.0),
                          2000000000LL), fl::AssemblyAddResult::ADDED);
  EXPECT_TRUE(assembler.status().ready);
}

TEST(InitialScanAssembler, TransformsEveryFrameIntoLatestBodyZup) {
  Cloud cloud;
  cloud.emplace_back(2.0F, 0.0F, 0.0F);
  fl::InitialAssemblyConfig config;
  config.voxel_size = 0.01;
  config.min_points = 1;
  config.frame_yaw_step_rad = 0.01;
  config.required_yaw_rad = 0.0;
  fl::InitialScanAssembler assembler(config);
  auto first = scanMessage(cloud, 1);
  auto latest = scanMessage(cloud, 2);
  const fl::Pose first_pose = pose2d(0.0, 0.0, 0.0);
  const fl::Pose latest_pose = pose2d(0.0, 0.0, M_PI / 2.0);
  ASSERT_EQ(assembler.add(first, first_pose, 1000000000LL),
            fl::AssemblyAddResult::ADDED);
  ASSERT_EQ(assembler.add(latest, latest_pose, 2000000000LL),
            fl::AssemblyAddResult::ADDED);
  const auto assembled =
      assembler.assembleLatest(latest_pose, 2000000000LL);
  EXPECT_EQ(assembled.header.frame_id, "body_zup");
  EXPECT_EQ(assembled.header.stamp.sec, 2);
  Cloud output;
  pcl::fromROSMsg(assembled, output);
  bool found_transformed_first = false;
  bool found_latest = false;
  for (const auto& point : output) {
    found_transformed_first |=
        std::hypot(point.x - 0.0F, point.y + 2.0F) < 0.02F;
    found_latest |= std::hypot(point.x - 2.0F, point.y) < 0.02F;
  }
  EXPECT_TRUE(found_transformed_first);
  EXPECT_TRUE(found_latest);
}

TEST(InitialScanAssembler, YawCoverageUnwrapsAcrossPi) {
  Cloud cloud;
  cloud.emplace_back(2.0F, 0.0F, 0.0F);
  fl::InitialAssemblyConfig config;
  config.voxel_size = 0.01;
  config.min_points = 1;
  config.frame_yaw_step_rad = M_PI / 180.0;
  fl::InitialScanAssembler assembler(config);
  auto first = scanMessage(cloud, 1);
  auto second = scanMessage(cloud, 2);
  ASSERT_EQ(assembler.add(
                first, pose2d(0.0, 0.0, 170.0 * M_PI / 180.0), 1000000000LL),
            fl::AssemblyAddResult::ADDED);
  ASSERT_EQ(assembler.add(
                second, pose2d(0.0, 0.0, -170.0 * M_PI / 180.0), 2000000000LL),
            fl::AssemblyAddResult::ADDED);
  EXPECT_NEAR(assembler.status().yaw_coverage_rad * 180.0 / M_PI, 20.0, 1e-6);
}

TEST(InitialScanAssembler, ExcessiveTranslationRebuildsWindow) {
  Cloud cloud;
  cloud.emplace_back(2.0F, 0.0F, 0.0F);
  fl::InitialAssemblyConfig config;
  config.voxel_size = 0.01;
  config.min_points = 1;
  fl::InitialScanAssembler assembler(config);
  auto first = scanMessage(cloud, 1);
  auto second = scanMessage(cloud, 2);
  ASSERT_EQ(assembler.add(first, pose2d(0.0, 0.0, 0.0), 1000000000LL),
            fl::AssemblyAddResult::ADDED);
  EXPECT_EQ(assembler.add(second, pose2d(0.6, 0.0, 0.2), 2000000000LL),
            fl::AssemblyAddResult::REBUILT_EXCESSIVE_TRANSLATION);
  EXPECT_EQ(assembler.status().accumulated_frames, 1U);
}

TEST(InitialScanAssembler, MissingTfAndStampMismatchRejectFrame) {
  Cloud cloud;
  cloud.emplace_back(2.0F, 0.0F, 0.0F);
  fl::InitialAssemblyConfig config;
  config.voxel_size = 0.01;
  config.min_points = 1;
  fl::InitialScanAssembler assembler(config);
  auto scan = scanMessage(cloud, 1);
  EXPECT_EQ(assembler.add(scan, std::nullopt, 1000000000LL),
            fl::AssemblyAddResult::TF_MISSING);
  EXPECT_EQ(assembler.add(scan, pose2d(0.0, 0.0, 0.0), 2000000000LL),
            fl::AssemblyAddResult::STAMP_MISMATCH);
  EXPECT_EQ(assembler.status().accumulated_frames, 0U);
}

TEST(XyGridMapManager, OptionalManifestAndCoverageGates) {
  const auto path = std::filesystem::temp_directory_path() /
      ("pcd_map_manager_" + std::to_string(getpid()) + ".pcd");
  ASSERT_EQ(pcl::io::savePCDFileBinary(path.string(), *scene()), 0);
  fl::MapManagerConfig config;
  config.minimum_local_points = 10;
  fl::XyGridMapManager manager(config);
  const auto loaded = manager.load(path.string(), path.string() + ".missing", "", false);
  EXPECT_TRUE(loaded.loaded);
  EXPECT_FALSE(loaded.verified);
  const auto local = manager.getLocalMap(Eigen::Vector3d::Zero(), 3.0, -2.0, 3.0);
  EXPECT_TRUE(local.center_inside_bounds);
  EXPECT_TRUE(local.center_inside_coverage);
  EXPECT_TRUE(local.enough_points);
  const auto outside = manager.getLocalMap(Eigen::Vector3d(100.0, 100.0, 0.0),
                                           3.0, -2.0, 3.0);
  EXPECT_FALSE(outside.center_inside_bounds);
  EXPECT_FALSE(outside.center_inside_coverage);
  std::filesystem::remove(path);
}

TEST(XyGridMapManager, StalePcdAndDatabaseHashesAreAuditOnly) {
  const auto stem = std::filesystem::temp_directory_path() /
      ("pcd_map_audit_" + std::to_string(getpid()));
  const auto pcd_path = stem.string() + ".pcd";
  const auto database_path = stem.string() + ".db";
  const auto manifest_path = stem.string() + ".yaml";
  ASSERT_EQ(pcl::io::savePCDFileBinary(pcd_path, *scene()), 0);
  {
    std::ofstream database(database_path, std::ios::binary);
    database << "sqlite metadata changed";
  }
  {
    std::ofstream manifest(manifest_path);
    manifest << "map_frame: map\n"
             << "pcd_path: \"" << pcd_path << "\"\n"
             << "pcd_sha256: stale-pcd-audit-hash\n"
             << "database_path: \"" << database_path << "\"\n"
             << "database_sha256: stale-db-audit-hash\n"
             << "voxel_layers: \"0.1,0.2\"\n"
             << "point_count: 1\n"
             << "bounds_min: \"0,0,0\"\n"
             << "bounds_max: \"1,1,1\"\n";
  }
  fl::MapManagerConfig config;
  config.minimum_local_points = 10;
  fl::XyGridMapManager manager(config);
  const auto loaded = manager.load(pcd_path, manifest_path, database_path, false);
  EXPECT_TRUE(loaded.loaded) << loaded.detail;
  EXPECT_FALSE(loaded.verified);
  EXPECT_FALSE(loaded.database_file_hash_changed);
  EXPECT_NE(loaded.detail.find("hash is not a startup gate"), std::string::npos);
  std::filesystem::remove(pcd_path);
  std::filesystem::remove(database_path);
  std::filesystem::remove(manifest_path);
}

TEST(XyGridMapManager, ConflictingManifestFrameIsRejected) {
  const auto stem = std::filesystem::temp_directory_path() /
      ("pcd_map_frame_" + std::to_string(getpid()));
  const auto pcd_path = stem.string() + ".pcd";
  const auto manifest_path = stem.string() + ".yaml";
  ASSERT_EQ(pcl::io::savePCDFileBinary(pcd_path, *scene()), 0);
  {
    std::ofstream manifest(manifest_path);
    manifest << "map_frame: odom\n";
  }
  fl::MapManagerConfig config;
  config.minimum_local_points = 10;
  fl::XyGridMapManager manager(config);
  const auto loaded = manager.load(pcd_path, manifest_path, "", false);
  EXPECT_FALSE(loaded.loaded);
  EXPECT_NE(loaded.detail.find("map_frame=map"), std::string::npos);
  std::filesystem::remove(pcd_path);
  std::filesystem::remove(manifest_path);
}

TEST(XyGridMapManager, UnreasonablePcdBoundsAreRejected) {
  Cloud collapsed;
  for (int index = 0; index < 20; ++index) {
    collapsed.emplace_back(1.0F, 2.0F, static_cast<float>(index) * 0.1F);
  }
  collapsed.width = collapsed.size();
  collapsed.height = 1;
  const auto path = std::filesystem::temp_directory_path() /
      ("pcd_map_bounds_" + std::to_string(getpid()) + ".pcd");
  ASSERT_EQ(pcl::io::savePCDFileBinary(path.string(), collapsed), 0);
  fl::MapManagerConfig config;
  config.minimum_local_points = 10;
  fl::XyGridMapManager manager(config);
  const auto loaded = manager.load(path.string(), "", "", false);
  EXPECT_FALSE(loaded.loaded);
  EXPECT_NE(loaded.detail.find("bounds"), std::string::npos);
  std::filesystem::remove(path);
}
