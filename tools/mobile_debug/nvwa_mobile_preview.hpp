#pragma once
// Optional final-canvas export. Latest-frame mailbox; JPEG encoding off the GUI loop.
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>
#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <cstdio>
#include <filesystem>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include <utility>
#include <exception>
#include <unistd.h>
namespace nvwa_mobile {
class Writer {
 public:
  explicit Writer(const char* channel) {
    const char* directory = std::getenv("NVWA_WEB_PREVIEW_DIR");
    if (!directory || !*directory) return;
    try {
      std::filesystem::create_directories(directory);
      output_ = std::string(directory) + "/" + channel + ".jpg";
      worker_ = std::thread([this] { run(); });
      enabled_ = true;
    } catch (const std::exception& e) {
      std::fprintf(stderr, "[mobile preview] %s\n", e.what());
    }
  }
  ~Writer() {
    { std::lock_guard<std::mutex> lock(mutex_); stop_ = true; }
    ready_.notify_one();
    if (worker_.joinable()) worker_.join();
  }
  void submit(const cv::Mat& canvas) noexcept {
    if (!enabled_ || canvas.empty()) return;
    const auto now = std::chrono::steady_clock::now();
    if (now - last_ < std::chrono::milliseconds(100)) return;
    std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
    if (!lock.owns_lock()) return;
    try {
      pending_ = canvas.clone();
      last_ = now;
      ready_.notify_one();
    } catch (const std::exception&) {}
  }
 private:
  void run() noexcept {
    while (true) {
      cv::Mat canvas;
      { std::unique_lock<std::mutex> lock(mutex_);
        ready_.wait(lock, [this] { return stop_ || !pending_.empty(); });
        if (stop_) return;
        canvas = std::move(pending_);
      }
      try {
        if (canvas.cols > 1440)
          cv::resize(canvas, canvas, cv::Size(1440, std::max(1, canvas.rows * 1440 / canvas.cols)));
        std::vector<uchar> bytes;
        if (!cv::imencode(".jpg", canvas, bytes, {cv::IMWRITE_JPEG_QUALITY, 78})) continue;
        std::string pattern = output_ + ".XXXXXX";
        std::vector<char> temporary(pattern.begin(), pattern.end());
        temporary.push_back('\0');
        int fd = ::mkstemp(temporary.data());
        if (fd < 0) continue;
        size_t offset = 0;
        while (offset < bytes.size()) {
          const auto written = ::write(fd, bytes.data() + offset, bytes.size() - offset);
          if (written <= 0) break;
          offset += static_cast<size_t>(written);
        }
        ::close(fd);
        if (offset == bytes.size()) std::rename(temporary.data(), output_.c_str());
        ::unlink(temporary.data());
      } catch (const std::exception& e) {
        if (!warned_) {
          std::fprintf(stderr, "[mobile preview] %s\n", e.what());
          warned_ = true;
        }
      }
    }
  }
  bool enabled_ = false, stop_ = false, warned_ = false;
  std::string output_;
  std::mutex mutex_;
  std::condition_variable ready_;
  cv::Mat pending_;
  std::thread worker_;
  std::chrono::steady_clock::time_point last_{};
};
inline void publish(const cv::Mat& canvas, const char* channel) noexcept {
  // Each viewer process publishes one channel; RGB and optical viewers are alternatives.
  try { static Writer writer(channel); writer.submit(canvas); }
  catch (const std::exception&) {}
}
}  // namespace nvwa_mobile
