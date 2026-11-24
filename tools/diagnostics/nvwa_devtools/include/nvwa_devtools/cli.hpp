// 命令行入口：`meic_vision_cli`。五个子命令与库函数一一对应，不带参数时打印用法。
//
// 五个子命令（都不需要 ROS、不需要相机）：
//
// ============ ==================================================
// --demo       离线跑通整条事实链（合成点云）
// --budget     打印 180 s 节拍账（方案 D）
// --rules      打印 V3 规则到视觉判据的映射（对照用）
// --selftest   配置/规则一致性自检，适合放进 CI 或赛前检查
// --profile    每帧各阶段耗时 + 20 Hz 预算门禁（超预算退出码非 0）
// ============ ==================================================
//
// 设计说明：入口刻意**没有** "--start" / "--run" 这类"开始任务"的命令。
// 视觉包不驱动任务；要跑任务请启动行为树（nvwa_br_mission_runner）。
#pragma once

#include <optional>
#include <string>
#include <vector>

namespace nvwa::devtools
{
int cli_run(const std::vector<std::string> & arguments);

int run_selftest(const std::optional<std::string> & config_path = std::nullopt);

int cli_main(int argc, char ** argv);
}  // namespace nvwa::devtools
