#include <filesystem>
#include <chrono>
#include <thread>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>
#include <sstream>
#include <stdexcept>

#include "meic_logo_pnp/logo_model.hpp"
#include "meic_logo_pnp/pipeline.hpp"
#ifdef MEIC_LOGO_PNP_HIGHGUI
#include <opencv2/highgui.hpp>
#endif
#include <yaml-cpp/yaml.h>
namespace fs = std::filesystem;
namespace
{
  // USB 相机重新插拔后序号会变（video2 -> video3），写死序号就会"昨天好好的今天打不开"。
  // 每个相机在 /dev 下有两个节点：index=0 是采集口，index=1 是元数据口，
  // 打开 index=1 会报 "not a capture device"，所以必须按 /sys 的 index 过滤。
  std::vector<int> auto_camera_candidates()
  {
    std::vector<std::pair<int, int>> found; // (video序号, index)
    try
    {
      for (const auto &entry : fs::directory_iterator("/sys/class/video4linux"))
      {
        const auto file = entry.path().filename().string();
        if (file.rfind("video", 0) != 0)
          continue;
        std::ifstream name_file(entry.path() / "name");
        std::string name;
        if (!std::getline(name_file, name))
          continue;
        if (name.find("Integrated") != std::string::npos)
          continue;
        if (name.find("USB") == std::string::npos && name.find("LRCP") == std::string::npos &&
            name.find("U3-") == std::string::npos)
          continue;
        std::ifstream index_file(entry.path() / "index");
        int node_index = 0;
        if (!(index_file >> node_index) || node_index != 0)
          continue; // 只要采集口
        found.emplace_back(std::stoi(file.substr(5)), node_index);
      }
    }
    catch (const std::exception &)
    {
    }
    std::sort(found.begin(), found.end());
    std::vector<int> out;
    for (const auto &f : found)
      out.push_back(f.first);
    return out;
  }
} // namespace

int main(int argc, char **argv)
{
  try
  {
    double true_distance_m = 0.0;
    double window_max_w = 1100.0, window_max_h = 760.0;
    std::string model, camera_path, source = "0", output, keypoint_file,
                                    backend = "auto", logo_model_path, capture_size;
    // 显示倍率只影响窗口，不影响测量分辨率。
    double display_scale = 2.0;
    bool show = false;
    nvwa::logo::Config config;
    // 配置文件先读，命令行参数再覆盖它 —— 这样"一行命令跑起来"和"临时改一个参数"
    // 两种用法都成立，且不需要在命令里堆一长串路径。
    std::string config_path;
    for (int i = 1; i + 1 < argc; ++i)
    {
      if (std::string(argv[i]) == "--config")
      {
        config_path = argv[i + 1];
        break;
      }
    }
    if (config_path.empty())
    {
      // 找默认配置：先看当前目录，再看可执行文件旁边的 share/（colcon install 布局），
      // 这样在仓库里直接跑、或者从任意目录跑安装好的二进制，都不用带参数。
      const auto exe_dir = fs::path(argv[0]).parent_path();
      std::vector<std::string> candidates{
          "config/logo_pnp.yaml",
          "src/custom/perception/meic_logo_pnp/config/logo_pnp.yaml",
          "install/meic_logo_pnp/share/meic_logo_pnp/config/logo_pnp.yaml"};
      if (!exe_dir.empty())
      {
        candidates.push_back((fs::absolute(exe_dir) / ".." / ".." / "share" / "meic_logo_pnp" /
                              "config" / "logo_pnp.yaml")
                                 .lexically_normal()
                                 .string());
      }
      for (const auto &candidate : candidates)
      {
        if (std::ifstream(candidate).good())
        {
          config_path = candidate;
          break;
        }
      }
    }
    if (!config_path.empty())
    {
      const auto node = YAML::LoadFile(config_path);
      // yaml 里的相对路径先按当前目录找，再沿配置文件所在目录逐级向上找 ——
      // 这样同一份 yaml 在仓库里、在 install/share 里、从任意目录启动都能用。
      const auto resolve = [&config_path](std::string &path)
      {
        if (path.empty() || fs::path(path).is_absolute())
        {
          return;
        }
        if (std::ifstream(path).good())
        {
          return;
        }
        const fs::path dir = fs::absolute(config_path).parent_path();
        for (fs::path cur = dir; !cur.empty(); cur = cur.parent_path())
        {
          const fs::path candidate = cur / path;
          if (std::ifstream(candidate).good())
          {
            path = candidate.string();
            return;
          }
          if (cur == cur.parent_path())
          {
            break;
          }
        }
      };
      const auto take = [&node](const char *key, std::string &out)
      {
        if (node[key])
        {
          out = node[key].as<std::string>();
        }
      };
      take("model", model);
      take("camera", camera_path);
      take("logo_model", logo_model_path);
      take("source", source);
      take("backend", backend);
      take("output", output);
      take("capture_size", capture_size);
      resolve(model);
      resolve(camera_path);
      resolve(logo_model_path);
      if (node["window_max_width"])
        window_max_w = node["window_max_width"].as<double>();
      if (node["window_max_height"])
        window_max_h = node["window_max_height"].as<double>();
      if (node["display_scale"])
        display_scale = std::max(1.0, node["display_scale"].as<double>());
      if (node["show"])
        show = node["show"].as<bool>();
      if (node["imgsz"])
        config.input_size = node["imgsz"].as<int>();
      if (node["conf"])
        config.detection_confidence = node["conf"].as<float>();
      if (node["kpt_conf"])
        config.keypoint_confidence = node["kpt_conf"].as<float>();
      if (node["nms_iou"])
        config.nms_iou = node["nms_iou"].as<float>();
      if (node["true_distance_m"])
        true_distance_m = node["true_distance_m"].as<double>();
      if (node["max_rms"])
        config.pnp.max_rms_px = node["max_rms"].as<double>();
      if (node["max_rms_rel"])
        config.max_rms_rel = node["max_rms_rel"].as<double>();
      if (node["roi_padding"])
        config.roi_padding = node["roi_padding"].as<double>();
      if (node["roi_refine"])
        config.roi_refine = node["roi_refine"].as<bool>();
      if (node["subpixel"])
        config.subpixel_refine = node["subpixel"].as<bool>();
      if (node["subpixel_win"])
        config.subpixel_win = node["subpixel_win"].as<int>();
      std::cout << "配置: " << config_path << "\n";
    }

    for (int i = 1; i < argc; ++i)
    {
      std::string arg = argv[i];
      auto value = [&]()
      {
        if (++i >= argc)
          throw std::invalid_argument("Missing value for " + arg);
        return std::string(argv[i]);
      };
      if (arg == "--config")
        value();
      else if (arg == "--logo-model")
        logo_model_path = value();
      else if (arg == "--model")
        model = value();
      else if (arg == "--camera")
        camera_path = value();
      else if (arg == "--true-distance")
        true_distance_m = std::stod(value());
      else if (arg == "--nms-iou")
        config.nms_iou = static_cast<float>(std::stod(value()));
      else if (arg == "--source")
        source = value();
      else if (arg == "--output")
        output = value();
      else if (arg == "--backend")
        backend = value();
      else if (arg == "--keypoints")
        keypoint_file = value();
      else if (arg == "--imgsz")
        config.input_size = std::stoi(value());
      else if (arg == "--conf")
        config.detection_confidence = std::stof(value());
      else if (arg == "--kpt-conf")
        config.keypoint_confidence = std::stof(value());
      else if (arg == "--max-rms")
        config.pnp.max_rms_px = std::stod(value());
      else if (arg == "--roi-padding")
        config.roi_padding = std::stod(value());
      else if (arg == "--roi-refine")
        config.roi_refine = true;
      else if (arg == "--capture-size")
        capture_size = value();
      else if (arg == "--display-scale")
        display_scale = std::max(1.0, std::stod(value()));
      else if (arg == "--subpixel")
        config.subpixel_refine = true;
      else if (arg == "--no-subpixel")
        config.subpixel_refine = false;
      else if (arg == "--subpixel-win")
        config.subpixel_win = std::stoi(value());
      else if (arg == "--show")
        show = true;
      else if (arg == "--no-show")
        show = false;
      else if (arg == "--help" || arg == "-h")
      {
        std::cout << "logo_pnp --model best.onnx|best.engine --camera "
                     "camera.yaml --source 0|video.mp4|image.jpg\n"
                  << "  [--backend auto|opencv|tensorrt] [--imgsz 640] [--conf "
                     ".25] [--kpt-conf .5]\n"
                  << "  [--max-rms 3] [--roi-refine] [--no-subpixel] [--subpixel-win 5]\n"
                  << "  [--roi-padding .15] "
                     "[--output output/] [--show]\n"
                  << "  [--logo-model config/paperlogo_big.yaml|paperlogo_small.yaml]\n"
                  << "  [--nms-iou .45] [--show|--no-show] [--capture-size 1280x960]\n"
                  << "  [--true-distance 0.60]  # 尺子量出真实距离，自检点表尺寸\n"
                  << "logo_pnp --camera camera.yaml --keypoints points.yaml "
                     "(no model required)\n";
        return 0;
      }
      else
        throw std::invalid_argument("Unknown option: " + arg);
    }
    if (camera_path.empty())
      throw std::invalid_argument(
          "--camera is required; use actual calibrated intrinsics");
    const auto camera = nvwa::logo::load_camera(camera_path);
    // 内参和点表错一个，距离就成倍错。把实际用到的口径打出来，省得事后靠猜。
    std::cout << "内参: fx=" << camera.intrinsics.fx << " fy=" << camera.intrinsics.fy
              << " @ " << camera.intrinsics.width << "x" << camera.intrinsics.height
              << "  (" << camera_path << ")\n";
    // 点表必须先于任何 PnP 确定：拿错一份会让距离按比例静默错一倍以上。
    if (!logo_model_path.empty())
    {
      std::string logo_error;
      const auto model_pts = nvwa::logo::load_logo_model(logo_model_path, logo_error);
      if (!logo_error.empty())
        throw std::invalid_argument(logo_error);
      nvwa::logo::set_active_logo_model(model_pts);
      std::cout << "logo 模型: " << model_pts.name << "  跨度 "
                << model_pts.span_m * 100.0 << " cm\n";
    }
    if (!(config.pnp.max_rms_px > 0) || !std::isfinite(config.pnp.max_rms_px))
      throw std::invalid_argument("--max-rms must be positive");
    if (!keypoint_file.empty())
    {
      auto y = YAML::LoadFile(keypoint_file);
      auto v = y["keypoints"];
      if (!v.IsSequence() || v.size() != 9)
        throw std::invalid_argument(
            "keypoints must contain 9 ordered [u,v,confidence] rows");
      nvwa::logo::servo::PoseDetection d;
      d.class_id = 0;
      d.score = 1;
      auto b = y["bbox_xyxy_px"];
      if (!b.IsSequence() || b.size() != 4)
        throw std::invalid_argument("bbox_xyxy_px requires [x1,y1,x2,y2]");
      d.box = {b[0].as<double>(), b[1].as<double>(), b[2].as<double>(),
               b[3].as<double>()};
      for (const auto &row : v)
      {
        if (row.size() != 3)
          throw std::invalid_argument("Each point is [u,v,confidence]");
        d.keypoints.push_back(
            {row[0].as<double>(), row[1].as<double>(), row[2].as<float>()});
      }
      auto result = nvwa::logo::solve_detection(
          d, {camera.intrinsics.width, camera.intrinsics.height}, camera,
          config);
      std::cout << nvwa::logo::frame_json({result}, 0, camera) << '\n';
      return result.pose.valid ? 0 : 2;
    }
    if (model.empty())
      throw std::invalid_argument("--model is required");
#ifndef MEIC_LOGO_PNP_HIGHGUI
    if (show)
      throw std::invalid_argument(
          "GUI disabled at build; omit --show and use --output");
#endif
    nvwa::logo::Pipeline pipeline(model, backend, config);
    std::ofstream json;
    if (!output.empty())
    {
      fs::create_directories(output);
      json.open(fs::path(output) / "results.jsonl");
      if (!json)
        throw std::runtime_error("Cannot open results.jsonl");
    }
    // 帧率（终端摘要与画面 HUD 共用）
    auto t_prev = std::chrono::steady_clock::now();
    double fps = 0.0;
    // 显示保持：只影响**画面上显示什么**，绝不影响 valid/distance 的语义。
    // 无目标时短暂保留上一次的距离并明确标注 (hold)，避免画面疯狂闪橙色；
    // 但终端和 results.jsonl 里该帧仍然是 null，不会把旧值当成新测量。
    constexpr double kHoldSeconds = 0.4;
    double hold_cm = 0.0;
    double hold_age = 1e9;
    auto consume = [&](const cv::Mat &frame_in, int index)
    {
      // 尺寸不一致时先缩到标定尺寸：内参只对应标定分辨率，直接拿 1280x720 的像素
      // 去配 640x480 的内参，距离会成倍出错（pipeline 也会直接拒绝）。
      cv::Mat frame = frame_in;
      if (frame.cols != camera.intrinsics.width || frame.rows != camera.intrinsics.height)
      {
        cv::resize(frame_in, frame,
                   cv::Size(camera.intrinsics.width, camera.intrinsics.height), 0, 0,
                   cv::INTER_AREA);
      }
      auto obs = pipeline.process(frame, camera);
      auto line = nvwa::logo::frame_json(obs, index, camera);
      // 完整 JSON 只落盘：终端一行一个结论，便于当场判断"量到没、多远"
      if (json)
        json << line << '\n';
      const auto t_now = std::chrono::steady_clock::now();
      const double dt = std::chrono::duration<double>(t_now - t_prev).count();
      t_prev = t_now;
      if (dt > 1e-6)
        fps = (fps <= 0.0) ? 1.0 / dt : 0.9 * fps + 0.1 * (1.0 / dt);

      // 选最近的一个有效目标（多目标时不按全图最高分乱配）
      const nvwa::logo::Observation *best = nullptr;
      for (const auto &o : obs)
        if (o.pose.valid && (!best || o.pose.tvec[2] < best->pose.tvec[2]))
          best = &o;

      // 点表自检：给一个**尺子量出来的真实距离**，反推点表该多大。
      // 关键点坐标系里的尺寸只要跟实物差 1 倍，距离就错 1 倍，靠这个数一眼看出来。
      if (best && true_distance_m > 0)
      {
        const auto &kps = best->detection.keypoints;
        const auto &model = nvwa::logo::active_logo_model();
        const double f = camera.intrinsics.fx;
        bool printed = false;
        for (const auto &pair : {std::pair<int, int>{1, 8}, std::pair<int, int>{2, 3}})
        {
          const int a = pair.first, b = pair.second;
          if (a >= static_cast<int>(kps.size()) || b >= static_cast<int>(kps.size()))
            continue;
          if (!kps[a].usable() || !kps[b].usable())
            continue;
          const double s_px =
              std::hypot(kps[a].u - kps[b].u, kps[a].v - kps[b].v);
          const double model_cm =
              cv::norm(model.points_m[a] - model.points_m[b]) * 100.0;
          const double real_cm = s_px * true_distance_m / f * 100.0;
          std::fprintf(stdout,
                       "【点表自检】kp%d-kp%d 模型 %6.2f cm | 实物推算 %6.2f cm | "
                       "%6.1f px | 点表应缩放 ×%.3f\n",
                       a, b, model_cm, real_cm, s_px,
                       model_cm > 0 ? real_cm / model_cm : 0.0);
          printed = true;
        }
        if (printed)
          std::fprintf(stdout,
                       "【点表自检】真值 %.3f m 时模型跨度为 %.2f cm；把 yaml 的 "
                       "span_scale 设成上面的倍数即可对齐实物\n",
                       true_distance_m, model.span_m * 100.0);
      }
      if (best)
      {
        hold_cm = cv::norm(best->pose.tvec) * 100.0;
        hold_age = 0.0;
      }
      else if (hold_age < 1e8)
      {
        hold_age += dt;
      }
      std::fflush(stdout);
      if (best)
      {
        std::fprintf(stdout, "frame %6d | distance %7.1f cm | depth %7.1f cm | %5.1f FPS\n",
                     index, cv::norm(best->pose.tvec) * 100.0,
                     best->pose.tvec[2] * 100.0, fps);
      }
      else
      {
        std::string why =
            obs.empty() ? std::string("NO_TARGET")
                        : (obs[0].pose.reason.empty() ? std::string("POSE_INVALID")
                                                      : obs[0].pose.reason);
        // 带上可用关键点数：INSUFFICIENT_POINTS 时能直接看出差几个点。
        if (!obs.empty())
        {
          why += " kp=" + std::to_string(obs[0].usable_keypoints) + "/9";
          // 真的剔除了外点才写出来：正常情况下不该出现，出现就要能看见
          if (obs[0].pose.used > 0 && obs[0].pose.used != obs[0].usable_keypoints)
            why += " used=" + std::to_string(obs[0].pose.used);
          // 残差集中在某一个点，还是整体都大 —— 这决定该剔点还是该换点表
          int worst = -1;
          double worst_px = 0.0;
          for (int i = 0; i < 9; ++i)
          {
            const double r = obs[0].keypoint_residual_px[i];
            if (std::isfinite(r) && r > worst_px)
            {
              worst_px = r;
              worst = i;
            }
          }
          if (!obs[0].pose.valid && worst >= 0)
          {
            char buf[48];
            std::snprintf(buf, sizeof(buf), " worst=kp%d:%.1fpx", worst + 1, worst_px);
            why += buf;
          }
        }
        if (hold_age <= kHoldSeconds)
        {
          std::fprintf(stdout, "frame %6d | hold %6.1f cm  | %-22s | %5.1f FPS\n",
                       index, hold_cm, why.c_str(), fps);
        }
        else
        {
          std::fprintf(stdout, "frame %6d | --              | %-22s | %5.1f FPS\n",
                       index, why.c_str(), fps);
        }
      }
      cv::Mat view;
      if (!output.empty() || show)
        view = nvwa::logo::annotate(frame, obs, camera);
      if (!output.empty())
      {
        std::ostringstream name;
        name << "frame_" << std::setw(6) << std::setfill('0') << index;
        if (!cv::imwrite((fs::path(output) / (name.str() + ".jpg")).string(),
                         view))
          throw std::runtime_error("Cannot write annotated frame");
        for (size_t i = 0; i < obs.size(); ++i)
          if (!obs[i].roi.empty())
            if (!cv::imwrite((fs::path(output) / (name.str() + "_roi_" +
                                                  std::to_string(i) + ".jpg"))
                                 .string(),
                             frame(obs[i].roi)))
              throw std::runtime_error("Cannot write ROI");
      }
      if (!view.empty())
      {
        // 算出来的 logo 原点用**红色**画出来：框是检测，点是解算结果，
        // 两者必须能分开看，否则框对而点位错时看不出来。
        for (const auto &o : obs)
        {
          if (!o.pose.valid)
            continue;
          const cv::Vec3d &t = o.pose.tvec;
          if (t[2] <= 0.0)
            continue;
          const int u = cvRound(camera.intrinsics.fx * t[0] / t[2] + camera.intrinsics.cx);
          const int v = cvRound(camera.intrinsics.fy * t[1] / t[2] + camera.intrinsics.cy);
          cv::drawMarker(view, cv::Point(u, v), cv::Scalar(0, 0, 255), cv::MARKER_CROSS, 28, 2);
          cv::circle(view, cv::Point(u, v), 5, cv::Scalar(0, 0, 255), -1);
          char tag[32];
          std::snprintf(tag, sizeof(tag), "%.1fcm", cv::norm(t) * 100.0);
          cv::putText(view, tag, cv::Point(u + 14, v - 14), cv::FONT_HERSHEY_SIMPLEX,
                      0.6, cv::Scalar(0, 0, 255), 2);
        }
        // 左上角：距离 + 帧率
        char hud[128];
        cv::Scalar colour(0, 0, 255);
        if (best)
        {
          std::snprintf(hud, sizeof(hud), "DIST %.1f cm   %.1f FPS",
                        cv::norm(best->pose.tvec) * 100.0, fps);
          colour = cv::Scalar(0, 255, 0);
        }
        else if (hold_age <= kHoldSeconds)
        {
          // 明确标 hold：这是**上一次**的测量，不是本帧的
          std::snprintf(hud, sizeof(hud), "HOLD %.1f cm (%.0fms)   %.1f FPS",
                        hold_cm, hold_age * 1000.0, fps);
          colour = cv::Scalar(0, 215, 255);
        }
        else if (!obs.empty())
        {
          std::snprintf(hud, sizeof(hud), "POSE INVALID   %.1f FPS", fps);
        }
        else
        {
          std::snprintf(hud, sizeof(hud), "NO TARGET   %.1f FPS", fps);
        }
        cv::rectangle(view, cv::Rect(0, 0, view.cols, 36), cv::Scalar(0, 0, 0), -1);
        cv::putText(view, hud, cv::Point(10, 26), cv::FONT_HERSHEY_SIMPLEX, 0.8,
                    colour, 2);
      }
#ifdef MEIC_LOGO_PNP_HIGHGUI
      if (show)
      {
        if (view.empty())
        {
          static bool warned = false;
          if (!warned)
          {
            std::fprintf(stderr,
                         "show=true 但没有可显示的画面（先确认相机出图）\n");
            warned = true;
          }
          return true;
        }
        if (display_scale > 1.0)
        {
          cv::Mat big;
          cv::resize(view, big, cv::Size(), display_scale, display_scale,
                     cv::INTER_LINEAR);
          view = big;
        }
        try
        {
          static bool announced = false;
          if (!announced)
          {
            // 窗口建不起来时 OpenCV 会抛异常；不打这一行的话，用户看到的是
            // "命令在跑但没有窗口"，根本无从判断是没连上 X 还是代码没执行到。
            // 采集尺寸变了窗口就跟着爆炸（1280x960 再放大 2 倍 = 2560x1920），
            // 所以按屏幕能装下来定窗口大小，超过就等比缩，比只靠 display_scale 靠谱。
            cv::namedWindow("meic_logo_pnp", cv::WINDOW_NORMAL | cv::WINDOW_KEEPRATIO);
            const double kMaxW = window_max_w, kMaxH = window_max_h;
            const double fit =
                std::min({1.0, kMaxW / std::max(1, view.cols), kMaxH / std::max(1, view.rows)});
            cv::resizeWindow("meic_logo_pnp", static_cast<int>(view.cols * fit),
                             static_cast<int>(view.rows * fit));
            // 放到左上角固定位置：默认位置容易被别的窗口盖住，看起来就像"没开"。
            cv::moveWindow("meic_logo_pnp", 40, 40);
            std::printf("窗口已打开: meic_logo_pnp  图像 %dx%d 显示 %dx%d（按 q 或 Esc 退出）\n",
                        view.cols, view.rows, static_cast<int>(view.cols * fit),
                        static_cast<int>(view.rows * fit));
            announced = true;
          }
          cv::imshow("meic_logo_pnp", view);
        }
        catch (const cv::Exception &e)
        {
          std::fprintf(stderr,
                       "开窗失败（多半是 DISPLAY 没连上）：%s\n  当前 DISPLAY=%s\n",
                       e.what(), std::getenv("DISPLAY") ? std::getenv("DISPLAY") : "(空)");
          return false;
        }
        int k = cv::waitKey(1);
        if (k == 27 || k == 'q')
          return false;
      }
#endif
      return true;
    };
    // File extensions gate imread so camera/video input does not produce
    // image-load warnings.
    auto ext = fs::path(source).extension().string();
    if (ext == ".jpg" || ext == ".jpeg" || ext == ".png" || ext == ".bmp" ||
        ext == ".JPG" || ext == ".PNG")
    {
      auto image = cv::imread(source);
      if (image.empty())
        throw std::runtime_error("Cannot read image: " + source);
      consume(image, 0);
      return 0;
    }
    cv::VideoCapture capture;
    bool digits = !source.empty() &&
                  source.find_first_not_of("0123456789") == std::string::npos;
    if (digits || source == "auto")
    {
      const auto candidates = auto_camera_candidates();
      if (candidates.empty())
        throw std::runtime_error(
            "没找到 USB 相机（/sys/class/video4linux 里没有 index=0 的 USB/LRCP 采集节点）");
      if (digits)
        capture.open(std::stoi(source));
      if (!capture.isOpened())
      {
        // 配置里的序号打不开（插拔后序号会变），按候选顺序逐个试，能出图才算数。
        for (const int candidate : candidates)
        {
          capture.open(candidate);
          if (capture.isOpened())
          {
            std::printf("自动选中相机 /dev/video%d（共 %zu 个候选）\n", candidate,
                        candidates.size());
            break;
          }
        }
      }
      // 采集分辨率可以和标定分辨率不同：相机的 1280x720 模式画面更大更清楚，
      // 但内参是按 640x480 标的，所以进算法前统一缩到标定尺寸，几何口径不变。
      int cap_w = camera.intrinsics.width;
      int cap_h = camera.intrinsics.height;
      if (!capture_size.empty())
      {
        const auto x = capture_size.find('x');
        if (x == std::string::npos)
          throw std::invalid_argument("--capture-size WxH");
        cap_w = std::stoi(capture_size.substr(0, x));
        cap_h = std::stoi(capture_size.substr(x + 1));
      }
      capture.set(cv::CAP_PROP_FRAME_WIDTH, cap_w);
      capture.set(cv::CAP_PROP_FRAME_HEIGHT, cap_h);
    }
    else
      capture.open(source);
    if (!capture.isOpened())
      throw std::runtime_error("Cannot open source: " + source);
    cv::Mat frame;
    int index = 0;
    // 相机偶尔丢一帧（USB 抖动 / 设备重置），read() 返回 false 就退出循环，
    // 在终端里看起来就是"程序自己闪退"。这里允许连续失败，一直取不到才报错。
    int misses = 0;
    for (;;)
    {
      if (!capture.read(frame) || frame.empty())
      {
        if (++misses == 1 || misses % 50 == 0)
          std::fprintf(stderr, "取帧失败 %d 次（相机掉线或忙），继续重试\n", misses);
        if (misses > 500)
          throw std::runtime_error("连续取帧失败，相机不可用");
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        continue;
      }
      misses = 0;
      if (!consume(frame, index++))
        break;
    }
    if (index == 0)
      throw std::runtime_error("No frames read");
    return 0;
  }
  catch (const std::exception &e)
  {
    std::cerr << "logo_pnp: " << e.what() << '\n';
    return 1;
  }
}
