// 行为树引擎（纯 C++17，不依赖 ROS）。
//
// 为什么自己写而不是引 BehaviorTree.CPP
// -------------------------------------
// 1. 我们要的语义比它严格：`SUCCESS` 不等于"子节点没报错"，而是
//    "动作结果 + 后验视觉事实都成立"（见 action_node.hpp）。这需要引擎能
//    在类型层面阻止"到时间就算成功"，而通用库的 `ActionNodeBase` 恰好鼓励那种写法。
// 2. 引擎本身不到 400 行，而"杀掉 RUNNING 子节点必须真的 cancel 掉在途 goal"
//    这条要靠我们的 `halt()` 语义来保证，外部库的 halt 与我们的 Action 生命周期对不上。
// 3. 依赖零 ROS，因此"超时/抢占/重试耗尽"可以用假时钟在毫秒内测完。
//
// 三值语义（保留参考项目的 TickStatus，但收紧 SUCCESS 的含义）
// ----------------------------------------------------------
//   SUCCESS  本 tick 判定该子树"确实完成了"
//   RUNNING  还需要后续 tick
//   FAILURE  本 tick 判定该子树"确实没完成"
//
// 引擎**只**负责组合这三个值。任何"完成"的业务含义都在叶子里定义。
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "nvwa_br_mission_runner/blackboard.hpp"

namespace nvwa::mission
{
// ---------------------------------------------------------------------------
// tick 三值
// ---------------------------------------------------------------------------
enum class TickStatus {
  SUCCESS,
  RUNNING,
  FAILURE,
};

const char * to_string(TickStatus status);

struct TickContext {
  double now_s = 0.0;
  std::uint64_t tick_index = 0;
};

// ---------------------------------------------------------------------------
// 节点
// ---------------------------------------------------------------------------
class Node;
using NodePtr = std::unique_ptr<Node>;

class Node
{
public:
  explicit Node(std::string name) : name_(std::move(name)) {}
  virtual ~Node() = default;

  Node(const Node &) = delete;
  Node & operator=(const Node &) = delete;

  const std::string & name() const { return name_; }

  virtual TickStatus tick(Blackboard & bb, const TickContext & ctx) = 0;

  virtual void halt(Blackboard & bb) { (void)bb; }

  virtual std::size_t child_count() const { return 0; }
  virtual const Node * child_at(std::size_t /*index*/) const { return nullptr; }

  virtual const Node * active_child() const { return nullptr; }

  const std::string & last_reason() const { return reason_; }

  const Node * find(const std::string & target) const;

protected:
  void set_reason(std::string reason) const { reason_ = std::move(reason); }
  void clear_reason() const { reason_.clear(); }

private:
  std::string name_;
  mutable std::string reason_;
};

// ---------------------------------------------------------------------------
// 叶子
// ---------------------------------------------------------------------------
struct LeafResult {
  TickStatus status = TickStatus::FAILURE;
  std::string reason;

  LeafResult() = default;
  LeafResult(TickStatus s) : status(s) {}  // NOLINT(google-explicit-constructor)
  LeafResult(TickStatus s, std::string why) : status(s), reason(std::move(why)) {}
};

class FunctionNode final : public Node
{
public:
  FunctionNode(std::string name, std::function<LeafResult(Blackboard &, const TickContext &)> body)
  : Node(std::move(name)), body_(std::move(body))
  {
    if (!body_) {
      throw std::invalid_argument("FunctionNode 需要非空的 body");
    }
  }

  TickStatus tick(Blackboard & bb, const TickContext & ctx) override
  {
    const LeafResult result = body_(bb, ctx);
    if (result.reason.empty()) {
      clear_reason();
    } else {
      set_reason(result.reason);
    }
    return result.status;
  }

private:
  std::function<LeafResult(Blackboard &, const TickContext &)> body_;
};

class Condition final : public Node
{
public:
  Condition(std::string name, std::function<bool(const Blackboard &, const TickContext &)> pred);

  Condition & with_reason(std::string reason_on_false);

  TickStatus tick(Blackboard & bb, const TickContext & ctx) override;

private:
  std::function<bool(const Blackboard &, const TickContext &)> pred_;
  std::string reason_on_false_;
};

// ---------------------------------------------------------------------------
// 组合节点
// ---------------------------------------------------------------------------
class Sequence final : public Node
{
public:
  Sequence(std::string name, std::vector<NodePtr> children);
  TickStatus tick(Blackboard & bb, const TickContext & ctx) override;
  void halt(Blackboard & bb) override;
  std::size_t child_count() const override { return children_.size(); }
  const Node * child_at(std::size_t index) const override;

  std::size_t index() const { return index_; }

  const Node * active_child() const override;

private:
  std::vector<NodePtr> children_;
  std::size_t index_ = 0;
};

class ReactiveSequence final : public Node
{
public:
  ReactiveSequence(std::string name, std::vector<NodePtr> children);
  TickStatus tick(Blackboard & bb, const TickContext & ctx) override;
  void halt(Blackboard & bb) override;
  std::size_t child_count() const override { return children_.size(); }
  const Node * child_at(std::size_t index) const override;
  const Node * active_child() const override;

private:
  std::vector<NodePtr> children_;
  std::size_t running_child_ = kNone;
  static constexpr std::size_t kNone = static_cast<std::size_t>(-1);
};

class Selector final : public Node
{
public:
  Selector(std::string name, std::vector<NodePtr> children);
  TickStatus tick(Blackboard & bb, const TickContext & ctx) override;
  void halt(Blackboard & bb) override;
  std::size_t child_count() const override { return children_.size(); }
  const Node * child_at(std::size_t index) const override;
  const Node * active_child() const override;

private:
  std::vector<NodePtr> children_;
  std::size_t index_ = 0;
};

class ReactiveSelector final : public Node
{
public:
  ReactiveSelector(std::string name, std::vector<NodePtr> children);
  TickStatus tick(Blackboard & bb, const TickContext & ctx) override;
  void halt(Blackboard & bb) override;
  std::size_t child_count() const override { return children_.size(); }
  const Node * child_at(std::size_t index) const override;
  const Node * active_child() const override;

  std::optional<std::size_t> running_index() const;

private:
  std::vector<NodePtr> children_;
  std::size_t running_child_ = kNone;
  static constexpr std::size_t kNone = static_cast<std::size_t>(-1);
};

// ---------------------------------------------------------------------------
// 装饰节点
// ---------------------------------------------------------------------------
class Retry final : public Node
{
public:
  Retry(std::string name, NodePtr child, unsigned max_attempts);

  TickStatus tick(Blackboard & bb, const TickContext & ctx) override;
  void halt(Blackboard & bb) override;
  std::size_t child_count() const override { return 1; }
  const Node * child_at(std::size_t index) const override;

  const Node * active_child() const override { return child_.get(); }

  unsigned attempts() const { return attempts_; }
  unsigned max_attempts() const { return max_attempts_; }
  bool exhausted() const { return attempts_ >= max_attempts_; }

private:
  NodePtr child_;
  unsigned max_attempts_ = 1;
  unsigned attempts_ = 0;
};

class Timeout final : public Node
{
public:
  Timeout(std::string name, NodePtr child, double timeout_s);

  TickStatus tick(Blackboard & bb, const TickContext & ctx) override;
  void halt(Blackboard & bb) override;
  std::size_t child_count() const override { return 1; }
  const Node * child_at(std::size_t index) const override;

  const Node * active_child() const override { return child_.get(); }

  bool timed_out() const { return timed_out_; }

private:
  NodePtr child_;
  double timeout_s_ = 0.0;
  bool started_ = false;
  double started_at_s_ = 0.0;
  bool timed_out_ = false;
};
}  // namespace nvwa::mission
