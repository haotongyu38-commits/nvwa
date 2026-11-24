// 配置测试：四级路径回退 + 与规则的交叉校验。
//
// 配置是唯一允许"人改"的输入，所以它必须自己会拒绝非法值。这里的每条拒绝断言都对应
// 一次真实事故：
// * 面级判据顺序反了 -> 半红半蓝被判成纯色 -> 8.1.4 送分；
// * TTL 缺槽组 -> 运行期查表落空，"这个槽位过期了没有"永远答不上来；
// * world_slots 里出现 storage/board -> 行为树派发非法任务（R1）；
// * 体素尺寸过大 -> 200 mm 件被降采样压没，从此"传递区没有可用塔顶"；
// * 塔位 z 与楼层不符 / 基座座面高度不符 -> 相机视野与对位高度整体错一层。
#include <gtest/gtest.h>
#include <unistd.h>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "nvwa_facts/config.hpp"
#include "nvwa_facts/rules.hpp"

namespace config = nvwa::facts::config;
namespace fs = std::filesystem;

using nvwa::facts::LayerRole;
using nvwa::facts::TeamColor;
using nvwa::facts::TowerSlot;

namespace
{
template<typename Exception, typename Callable>
std::string expect_throws(Callable && callable)
{
  try {
    callable();
  } catch (const Exception & error) {
    return error.what();
  } catch (const std::exception & error) {
    ADD_FAILURE() << "抛出了非预期类型：" << error.what();
    return {};
  }
  ADD_FAILURE() << "预期的异常没有抛出";
  return {};
}

config::VisionConfig load_valid_config()
{
  return config::VisionConfig::from_yaml(std::nullopt, TeamColor::RED);
}

class ScopedEnvironment
{
public:
  ScopedEnvironment(const char * name, const std::string & value)
  : name_(name)
  {
    const char * existing = std::getenv(name);
    if (existing != nullptr) {
      had_value_ = true;
      previous_ = existing;
    }
    ::setenv(name_.c_str(), value.c_str(), 1);
  }

  ~ScopedEnvironment()
  {
    if (had_value_) {
      ::setenv(name_.c_str(), previous_.c_str(), 1);
    } else {
      ::unsetenv(name_.c_str());
    }
  }

  ScopedEnvironment(const ScopedEnvironment &) = delete;
  ScopedEnvironment & operator=(const ScopedEnvironment &) = delete;

private:
  std::string name_;
  std::string previous_;
  bool had_value_ = false;
};
}  // namespace

TEST(ConfigPathTest, ResolvesToInstalledOrSourceCopy)
{
  // 真机（以及 source install/setup.bash 后的测试）应优先使用安装目录；
  // 没装 ROS、没 build 的离线开发则回退源码树。两种路径都必须存在，且都不能
  // 因为工作目录变化而失效。
  const std::string path = config::resolve_config_path();
  EXPECT_TRUE(fs::exists(path));
  EXPECT_EQ(fs::path(path).filename(), "vision.yaml") << "实际路径：" << path;
  EXPECT_NE(path.find("nvwa_br_bringup"), std::string::npos) << "实际路径：" << path;
}

TEST(ConfigPathTest, ExplicitMissingPathIsRejected)
{
  // 显式指定的路径不存在时必须立刻失败：静默回退到别的配置文件会让
  // "我以为我改了参数"变成赛场上最贵的一次误解。
  const std::string message = expect_throws<config::ConfigFileNotFound>(
    [] { config::resolve_config_path("/nonexistent/vision.yaml"); });
  EXPECT_NE(message.find("不存在"), std::string::npos) << message;
}

TEST(ConfigPathTest, EnvironmentVariableWinsOverSourceTree)
{
  const fs::path temporary = fs::temp_directory_path() / "nvwa_facts_env.yaml";
  {
    std::ofstream stream(temporary);
    stream << "frames: {base: base_link}\n";
  }
  {
    const ScopedEnvironment environment("MEIC_VISION_CONFIG", temporary.string());
    EXPECT_EQ(config::resolve_config_path(), temporary.string());
  }
  // 指向不存在的文件时必须报错，而不是继续回退（第四级会把真问题藏起来）。
  {
    const ScopedEnvironment environment("MEIC_VISION_CONFIG", "/nonexistent/env.yaml");
    const std::string message = expect_throws<config::ConfigFileNotFound>(
      [] { config::resolve_config_path(); });
    EXPECT_NE(message.find("MEIC_VISION_CONFIG"), std::string::npos) << message;
  }
  std::error_code code;
  fs::remove(temporary, code);
}

TEST(ConfigLoadTest, ParsesFramesExtrinsicsAndCameras)
{
  const config::VisionConfig vision = load_valid_config();
  EXPECT_EQ(vision.base_frame, "base_link");
  EXPECT_EQ(vision.head_frame, "head_camera_link");
  EXPECT_EQ(vision.wrist_frame, "wrist_camera_link");
  EXPECT_NEAR(vision.head_to_base.translation.x, 0.22, 1e-9);
  EXPECT_NEAR(vision.head_to_base.translation.z, 1.28, 1e-9);
  EXPECT_NEAR(vision.head_to_base.rpy[0], -1.5707963, 1e-9);

  EXPECT_EQ(vision.cameras.head.rgb_topic, "/nuwa/camera_head/rgb");
  EXPECT_EQ(vision.cameras.head.info_topic, "/nuwa/camera_head/camera_info");
  EXPECT_NEAR(vision.cameras.head.intrinsics.fx, 447.0, 1e-9);
  EXPECT_EQ(vision.cameras.head.intrinsics.width, 848);
  EXPECT_EQ(vision.cameras.head.intrinsics.height, 480);
  EXPECT_EQ(vision.cameras.wrist.points_topic, "/nuwa/camera_wrist/points");

  // 异构双相机声明：型号 + 独立 depth_topic（单一来源 vision.yaml）。
  EXPECT_EQ(vision.cameras.head.type, "azure_kinect");
  EXPECT_EQ(vision.cameras.wrist.type, "realsense_d455");
  EXPECT_EQ(vision.cameras.head.depth_topic, "/nuwa/camera_head/depth");
  EXPECT_EQ(vision.cameras.wrist.depth_topic, "/nuwa/camera_wrist/depth");

  // 面级判据（术语 13 / 3.5.6）：pure_dominance 必须高于 mixed_high。
  EXPECT_NEAR(vision.cameras.face.pure_dominance, 0.85, 1e-9);
  EXPECT_NEAR(vision.cameras.face.mixed_low, 0.35, 1e-9);
  EXPECT_NEAR(vision.cameras.face.mixed_high, 0.65, 1e-9);
  EXPECT_NEAR(vision.cameras.face.min_coverage, 0.60, 1e-9);
  EXPECT_EQ(vision.cameras.face.min_samples, 20);
  EXPECT_GT(vision.cameras.face.pure_dominance, vision.cameras.face.mixed_high);

  EXPECT_EQ(vision.cameras.chromaticity.min_sum, 40);
  EXPECT_NEAR(vision.cameras.chromaticity.red_r_min, 0.42, 1e-9);
  EXPECT_NEAR(vision.cameras.chromaticity.red_r_minus_b_min, 0.06, 1e-9);
  EXPECT_NEAR(vision.cameras.chromaticity.blue_b_minus_r_min, 0.10, 1e-9);
  EXPECT_NEAR(vision.cameras.chromaticity.blue_b_minus_g_min, 0.06, 1e-9);
  EXPECT_NEAR(vision.cameras.roi_normalized[0], 0.02, 1e-9);
  EXPECT_NEAR(vision.cameras.roi_normalized[2], 0.98, 1e-9);
  EXPECT_EQ(vision.cameras.min_component_pixels, 60);
}

TEST(ConfigLoadTest, ParsesPointCloudRoiAndOutlier)
{
  const config::VisionConfig vision = load_valid_config();
  EXPECT_NEAR(vision.point_cloud.roi_min.x, 0.10, 1e-9);
  EXPECT_NEAR(vision.point_cloud.roi_min.z, -0.20, 1e-9);
  EXPECT_NEAR(vision.point_cloud.roi_max.x, 2.80, 1e-9);
  // 上界必须覆盖 L2 上的三层塔（1.8 m），否则 L2 区域会被 ROI 直接裁掉。
  EXPECT_GE(vision.point_cloud.roi_max.z, 1.90);
  EXPECT_GE(vision.point_cloud.roi_max.z, nvwa::facts::rules::FIELD.tower_top_z_on_l2_m());
  EXPECT_EQ(vision.point_cloud.ground.max_iterations, 80);
  EXPECT_NEAR(vision.point_cloud.ground.distance_threshold, 0.005, 1e-9);
  EXPECT_NEAR(vision.point_cloud.ground.normal_hint.z, 1.0, 1e-12);
  // 体素必须远小于最小件（200 mm）：20 mm 的旧值会把件和夹爪压成一团。
  EXPECT_NEAR(vision.point_cloud.voxel_size, 0.005, 1e-9);
  EXPECT_LE(vision.point_cloud.voxel_size, nvwa::facts::rules::TOP.max_edge_m() / 10.0);
  EXPECT_EQ(vision.point_cloud.k_neighbors, 8);
  EXPECT_NEAR(vision.point_cloud.stddev_multiplier, 1.5, 1e-9);
}

TEST(ConfigLoadTest, ParsesOperatorsAndSchedule)
{
  const config::VisionConfig vision = load_valid_config();
  // O_top 的视角下限：15 度（可达臂展与可辨识性的折中，见 vision.yaml 注释）。
  EXPECT_NEAR(vision.operators.top.min_view_angle_deg, 15.0, 1e-9);
  EXPECT_NEAR(vision.operators.top.max_view_angle_deg, 55.0, 1e-9);
  EXPECT_NEAR(vision.operators.top.face_plane_rms_max_m, 0.004, 1e-9);
  EXPECT_EQ(vision.operators.top.min_visible_faces, 2);
  EXPECT_NEAR(vision.operators.box.top_band_m, 0.012, 1e-9);
  EXPECT_EQ(vision.operators.box.min_top_pixels, 3000);
  EXPECT_NEAR(vision.operators.slot.max_verticality_deg, 3.0, 1e-9);
  EXPECT_NEAR(vision.operators.hole.distance_threshold_m, 0.004, 1e-9);
  EXPECT_NEAR(vision.operators.ball.radius_tolerance_m, 0.003, 1e-9);
  EXPECT_NEAR(vision.operators.logo.min_score, 0.80, 1e-9);
  EXPECT_NEAR(vision.operators.logo.max_age_ms, 250.0, 1e-9);
  EXPECT_NEAR(vision.operators.transfer.cluster_tolerance_m, 0.030, 1e-9);

  EXPECT_NEAR(vision.view.arm_reach_m, 0.95, 1e-9);
  EXPECT_EQ(vision.view.candidate_azimuths_deg.size(), 8U);
  EXPECT_EQ(vision.view.candidate_radii_m.size(), 2U);
  EXPECT_EQ(vision.view.max_view_attempts, 3);
  EXPECT_EQ(vision.view.cost_weights.size(), 5U);
  EXPECT_EQ(vision.view.confidence_target.size(), 6U);
  EXPECT_NEAR(vision.view.confidence_target.at("top"), 0.90, 1e-9);

  EXPECT_NEAR(vision.budget.pick_s, 8.0, 1e-9);
  EXPECT_NEAR(vision.budget.stone_align_s, 18.0, 1e-9);
  EXPECT_TRUE(vision.budget.climb_ramp_once);
  EXPECT_TRUE(vision.budget.climb_stair_once);
}

TEST(ConfigLoadTest, ParsesTtlsTowersPedestalsAndSlots)
{
  const config::VisionConfig vision = load_valid_config();
  // 每个槽组都必须有 TTL，否则运行期查表落空。
  EXPECT_NEAR(vision.ttls.at("transfer"), 5.0, 1e-9);
  EXPECT_NEAR(vision.ttls.at("tower"), 10.0, 1e-9);
  EXPECT_NEAR(vision.ttls.at("pedestal"), 10.0, 1e-9);
  EXPECT_NEAR(vision.ttls.at("robot_pose"), 0.1, 1e-9);
  EXPECT_NEAR(vision.static_before_measurement_s, 0.30, 1e-9);
  EXPECT_NEAR(vision.pose_max_age_s, 0.10, 1e-9);

  // 世界槽位只含 BR 能观测的三组（R1）。
  EXPECT_EQ(vision.world_slots.size(), 3U);
  EXPECT_EQ(vision.world_slots.count("transfer"), 1U);
  EXPECT_EQ(vision.world_slots.count("storage"), 0U);
  EXPECT_EQ(vision.world_slots.at("transfer").size(), 6U);
  EXPECT_EQ(vision.world_slots.at("pedestal").at(0), "central_base");
  EXPECT_EQ(vision.world_slots.at("robot_pose").at(0), "field_tag");

  ASSERT_EQ(vision.towers.size(), 5U);
  const TowerSlot & private_tower = vision.tower("l1_private_1");
  EXPECT_EQ(private_tower.level, "L1");
  EXPECT_FALSE(private_tower.is_public);
  // 楼层底面高度由规则推导（L1=0.6 / L2=0.9），不写在配置里。
  EXPECT_NEAR(private_tower.floor_z_m, 0.600, 1e-9);
  EXPECT_NEAR(private_tower.center_map.z, 0.600, 1e-9);
  EXPECT_FALSE(private_tower.is_public_build_zone());

  const TowerSlot & public_tower = vision.tower("l1_public_1");
  EXPECT_TRUE(public_tower.is_public_build_zone());  // 3.6.1 的"公共建塔处"资格

  const TowerSlot & l2_tower = vision.tower("l2_center_1");
  EXPECT_NEAR(l2_tower.floor_z_m, 0.900, 1e-9);
  EXPECT_TRUE(l2_tower.is_public_build_zone());

  ASSERT_EQ(vision.pedestals.size(), 1U);
  const config::PedestalConfig & pedestal = vision.pedestal("central_base");
  EXPECT_NEAR(pedestal.rim_z_m, 1.70, 1e-9);  // L2 0.9 + 基座 0.8（术语 20）
  EXPECT_NEAR(pedestal.outer_radius_m, 0.135, 1e-9);
  EXPECT_NEAR(pedestal.to_slot_center().z, 1.70, 1e-9);

  EXPECT_EQ(vision.tracking.backend, "botsort");
  EXPECT_EQ(vision.tracking.frame_rate, 15);
  EXPECT_NEAR(vision.tracking.ema_alpha, 0.55, 1e-9);
  EXPECT_NEAR(vision.events.low_confidence_threshold, 0.50, 1e-9);
  EXPECT_NEAR(vision.events.low_confidence_repeat_s, 2.0, 1e-9);
  EXPECT_EQ(vision.team, TeamColor::RED);
}

TEST(ConfigLoadTest, AccessorsAndOperatorLookup)
{
  const config::VisionConfig vision = load_valid_config();
  EXPECT_EQ(vision.layer_height(LayerRole::FOUNDATION), 0.350);
  EXPECT_EQ(vision.layer_height(LayerRole::MIDDLE), 0.350);
  EXPECT_EQ(vision.layer_height(LayerRole::TOP), 0.200);

  // operator_config 是 variant：取出来的必须是**对应那一个**配置类型。
  const config::OperatorConfig top = vision.operator_config("top");
  ASSERT_TRUE(std::holds_alternative<config::TopOperatorConfig>(top));
  EXPECT_NEAR(std::get<config::TopOperatorConfig>(top).min_view_angle_deg, 15.0, 1e-9);
  EXPECT_TRUE(std::holds_alternative<config::BoxOperatorConfig>(vision.operator_config("box")));

  // 未配置的 id 必须抛异常：静默返回默认值会让"配错了名字"变成运行期幽灵 bug。
  EXPECT_THROW(vision.pedestal("nope"), std::out_of_range);
  EXPECT_THROW(vision.tower("nope"), std::out_of_range);
  EXPECT_THROW(vision.operator_config("nope"), std::out_of_range);
}

TEST(ConfigValidationTest, RejectsInvertedFaceThresholds)
{
  config::VisionConfig vision = load_valid_config();
  vision.cameras.face.pure_dominance = 0.60;  // 低于 mixed_high=0.65
  const std::string message = expect_throws<config::ConfigError>([&vision] { vision.validate(); });
  EXPECT_NE(message.find("面级判据顺序错误"), std::string::npos) << message;

  vision.cameras.face.pure_dominance = 0.85;
  vision.cameras.face.mixed_low = 0.70;  // mixed_low >= mixed_high
  const std::string second = expect_throws<config::ConfigError>([&vision] { vision.validate(); });
  EXPECT_NE(second.find("mixed_low"), std::string::npos) << second;
}

TEST(ConfigValidationTest, RejectsMissingTtlGroup)
{
  config::VisionConfig vision = load_valid_config();
  vision.ttls.erase("tower");
  const std::string message = expect_throws<config::ConfigError>([&vision] { vision.validate(); });
  EXPECT_NE(message.find("缺少槽组 TTL"), std::string::npos) << message;
  EXPECT_NE(message.find("tower"), std::string::npos) << message;
}

TEST(ConfigValidationTest, RejectsForbiddenAndUnknownSlotGroups)
{
  // R1 的守门断言：把 storage 加进 BR 的世界槽位必须被拒绝（3.4.1 说那是 TR 的活）。
  config::VisionConfig forbidden = load_valid_config();
  forbidden.world_slots["storage"] = {"col_1"};
  const std::string message =
    expect_throws<config::ConfigError>([&forbidden] { forbidden.validate(); });
  EXPECT_NE(message.find("不属于 BR 职责"), std::string::npos) << message;
  EXPECT_NE(message.find("3.4.1"), std::string::npos) << "错误信息里必须带条号";

  config::VisionConfig unknown = load_valid_config();
  unknown.world_slots["ground_board_5x5"] = {"cell_1"};
  const std::string second =
    expect_throws<config::ConfigError>([&unknown] { unknown.validate(); });
  // ground_board_5x5 在禁止表里，因此先被"不属于 BR 职责"拦住。
  EXPECT_NE(second.find("不属于 BR 职责"), std::string::npos) << second;

  config::VisionConfig board = load_valid_config();
  board.world_slots["board"] = {"cell_1"};
  const std::string third = expect_throws<config::ConfigError>([&board] { board.validate(); });
  EXPECT_NE(third.find("未知槽组"), std::string::npos) << third;
}

TEST(ConfigValidationTest, RejectsVoxelSizeThatSwallowsTopPiece)
{
  config::VisionConfig vision = load_valid_config();
  vision.point_cloud.voxel_size = 0.05;  // 大于 0.200/10 = 0.020
  const std::string message = expect_throws<config::ConfigError>([&vision] { vision.validate(); });
  EXPECT_NE(message.find("过大"), std::string::npos) << message;
}

TEST(ConfigValidationTest, RejectsTowerHeightNotMatchingLevel)
{
  // L2 塔位的 center_map.z 写成 L1 的高度：相机视野与对位高度整体错一层，
  // 而运行期不会报任何错 —— 所以必须在加载期拦住。
  config::VisionConfig vision = load_valid_config();
  vision.towers.front().center_map.z = 0.900;
  const std::string message = expect_throws<config::ConfigError>([&vision] { vision.validate(); });
  EXPECT_NE(message.find("不符"), std::string::npos) << message;
  EXPECT_NE(message.find("l1_private_1"), std::string::npos) << message;
}

TEST(ConfigValidationTest, RejectsEmptyTowerListAndBadPedestalRim)
{
  config::VisionConfig empty = load_valid_config();
  empty.towers.clear();
  const std::string message = expect_throws<config::ConfigError>([&empty] { empty.validate(); });
  EXPECT_NE(message.find("至少配置一个建塔处"), std::string::npos) << message;

  config::VisionConfig pedestal = load_valid_config();
  pedestal.pedestals.front().rim_z_m = 1.20;  // 规则推导应为 1.70
  const std::string second =
    expect_throws<config::ConfigError>([&pedestal] { pedestal.validate(); });
  EXPECT_NE(second.find("术语 20"), std::string::npos) << second;
}

TEST(ConfigLoadTest, RejectsStructurallyBrokenYaml)
{
  const fs::path temporary = fs::temp_directory_path() / "nvwa_facts_broken.yaml";
  {
    // 根节点不是映射（例如只写了一行字符串）。
    std::ofstream stream(temporary);
    stream << "- just\n- a\n- list\n";
  }
  const std::string message = expect_throws<config::ConfigError>(
    [&temporary] { config::VisionConfig::from_yaml(temporary.string()); });
  EXPECT_NE(message.find("根节点"), std::string::npos) << message;

  {
    // 缺必填块（frames）：错误信息必须点明"缺在哪个文件哪一节"。
    std::ofstream stream(temporary);
    stream << "camera: {}\n";
  }
  const std::string second = expect_throws<config::ConfigError>(
    [&temporary] { config::VisionConfig::from_yaml(temporary.string()); });
  EXPECT_NE(second.find("frames"), std::string::npos) << second;

  std::error_code code;
  fs::remove(temporary, code);
}
