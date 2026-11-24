// 离线候选回放工具：本地 RGB（可选 Depth/CameraInfo）→ 生产 ImagePreprocessor::scan()
// → 真实像素掩膜叠加 → annotated.png + 阶段 JSON。
//
// 与 --synthetic 的区别
// --------------------
// --synthetic 造一份完整事实再渲染（走 VisionPipeline + convert）；
// 本工具只做**候选提取**这一层：读一张真实/合成 RGB，用与生产完全相同的色度判据与
// 4 连通域（ImagePreprocessor::scan）提取候选 + 实际像素掩膜，再叠加到原图。
// 它不写 WorldState、不发任务事件、不判比赛语义 —— 因此能在"没有 ScanRequest、
// 没有合格比赛方块"的情况下回答"这帧画面上到底有没有红/蓝像素候选"。
#pragma once

namespace nvwa::detector
{
// 顶层入口：argc/argv 与 main 相同。返回进程退出码。
int run_replay(int argc, char ** argv);
}  // namespace nvwa::detector
