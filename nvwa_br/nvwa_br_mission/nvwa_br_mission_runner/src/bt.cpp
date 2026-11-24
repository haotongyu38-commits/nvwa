#include "nvwa_br_mission_runner/bt.hpp"

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace nvwa::mission
{
namespace
{
constexpr double kEps = 1e-9;

constexpr std::size_t kNoChild = static_cast<std::size_t>(-1);
}  // namespace

const char * to_string(TickStatus status)
{
  switch (status) {
    case TickStatus::SUCCESS: return "SUCCESS";
    case TickStatus::RUNNING: return "RUNNING";
    case TickStatus::FAILURE: return "FAILURE";
  }
  return "TICK_UNKNOWN";
}

// ---------------------------------------------------------------------------
// Node
// ---------------------------------------------------------------------------
const Node * Node::find(const std::string & target) const
{
  if (name_ == target) {
    return this;
  }
  for (std::size_t i = 0; i < child_count(); ++i) {
    const Node * c = child_at(i);
    if (c == nullptr) {
      continue;
    }
    if (const Node * hit = c->find(target)) {
      return hit;
    }
  }
  return nullptr;
}

// ---------------------------------------------------------------------------
// Condition
// ---------------------------------------------------------------------------
Condition::Condition(std::string name, std::function<bool(const Blackboard &, const TickContext &)> pred)
: Node(std::move(name)), pred_(std::move(pred))
{
  if (!pred_) {
    throw std::invalid_argument("Condition 需要非空的谓词");
  }
}

Condition & Condition::with_reason(std::string reason_on_false)
{
  reason_on_false_ = std::move(reason_on_false);
  return *this;
}

TickStatus Condition::tick(Blackboard & bb, const TickContext & ctx)
{
  // 谓词可能抛异常（比如 std::stoi 之类），但更重要的是：谓词为假时必须留下
  // 原因码，否则日志里只能看到 FAILURE 而不知道是不满足哪一条。
  if (pred_(bb, ctx)) {
    clear_reason();
    return TickStatus::SUCCESS;
  }
  set_reason(reason_on_false_.empty() ? "CONDITION_FALSE" : reason_on_false_);
  return TickStatus::FAILURE;
}

// ---------------------------------------------------------------------------
// 子节点访问辅助
// ---------------------------------------------------------------------------
namespace
{
const Node * at(const std::vector<NodePtr> & children, std::size_t index)
{
  if (index >= children.size()) {
    return nullptr;
  }
  return children[index].get();
}

void halt_all(const std::vector<NodePtr> & children, Blackboard & bb)
{
  for (const auto & child : children) {
    if (child) {
      child->halt(bb);
    }
  }
}

std::vector<NodePtr> take(std::vector<NodePtr> children)
{
  if (children.empty()) {
    throw std::invalid_argument("组合节点需要至少一个子节点");
  }
  for (const auto & child : children) {
    if (!child) {
      throw std::invalid_argument("组合节点不允许空子节点");
    }
  }
  return children;
}
}  // namespace

// ---------------------------------------------------------------------------
// Sequence（有记忆）
// ---------------------------------------------------------------------------
Sequence::Sequence(std::string name, std::vector<NodePtr> children)
: Node(std::move(name)), children_(take(std::move(children)))
{
}

const Node * Sequence::child_at(std::size_t index) const { return at(children_, index); }

const Node * Sequence::active_child() const { return at(children_, index_); }

TickStatus Sequence::tick(Blackboard & bb, const TickContext & ctx)
{
  if (index_ >= children_.size()) {
    index_ = 0;
    return TickStatus::SUCCESS;
  }

  while (index_ < children_.size()) {
    const TickStatus status = children_[index_]->tick(bb, ctx);

    if (status == TickStatus::RUNNING) {
      // 记住进度：下次从这同一个子节点继续。
      return TickStatus::RUNNING;
    }

    if (status == TickStatus::FAILURE) {
      // 失败时把**整条**子序列都停掉，并把进度归零。
      //
      // 归零是刻意的：这样 `Retry(Sequence(...))` 的语义是"这一组步骤从头再来"，
      // 而不是"卡在失败的那一步反复试"。两种语义都说得通，但只有前者
      // 在"扫描 → 放置 → 重新扫描"这类流程里是正确的 —— 卡在放置那一步重试
      // 会在塔上叠第二个方块。
      halt_all(children_, bb);
      index_ = 0;
      return TickStatus::FAILURE;
    }

    ++index_;
  }

  index_ = 0;
  return TickStatus::SUCCESS;
}

void Sequence::halt(Blackboard & bb)
{
  halt_all(children_, bb);
  index_ = 0;
}

// ---------------------------------------------------------------------------
// ReactiveSequence（无记忆）
// ---------------------------------------------------------------------------
ReactiveSequence::ReactiveSequence(std::string name, std::vector<NodePtr> children)
: Node(std::move(name)), children_(take(std::move(children)))
{
}

const Node * ReactiveSequence::child_at(std::size_t index) const { return at(children_, index); }

const Node * ReactiveSequence::active_child() const
{
  return running_child_ == kNoChild ? nullptr : at(children_, running_child_);
}

TickStatus ReactiveSequence::tick(Blackboard & bb, const TickContext & ctx)
{
  for (std::size_t i = 0; i < children_.size(); ++i) {
    const TickStatus status = children_[i]->tick(bb, ctx);

    if (status == TickStatus::FAILURE) {
      // 前置条件在这一 tick 变成了假 -> 立刻放弃正在跑的后续子节点。
      //
      // 这是"塔在动作中途被推倒"能被及时发现的机制：合法性检查是第 0 个子节点，
      // 每个 tick 都重新评估，一旦失败就现在停下，而不是按上一次的结论往下做。
      if (running_child_ != kNoChild) {
        children_[running_child_]->halt(bb);
        running_child_ = kNoChild;
      }
      return TickStatus::FAILURE;
    }

    if (status == TickStatus::RUNNING) {
      if (running_child_ != kNoChild && running_child_ != i) {
        children_[running_child_]->halt(bb);
      }
      running_child_ = i;
      return TickStatus::RUNNING;
    }
    // SUCCESS -> 检查下一个
  }

  if (running_child_ != kNoChild) {
    children_[running_child_]->halt(bb);
    running_child_ = kNoChild;
  }
  return TickStatus::SUCCESS;
}

void ReactiveSequence::halt(Blackboard & bb)
{
  halt_all(children_, bb);
  running_child_ = kNoChild;
}

// ---------------------------------------------------------------------------
// Selector（有记忆）
// ---------------------------------------------------------------------------
Selector::Selector(std::string name, std::vector<NodePtr> children)
: Node(std::move(name)), children_(take(std::move(children)))
{
}

const Node * Selector::child_at(std::size_t index) const { return at(children_, index); }

const Node * Selector::active_child() const { return at(children_, index_); }

TickStatus Selector::tick(Blackboard & bb, const TickContext & ctx)
{
  while (index_ < children_.size()) {
    const TickStatus status = children_[index_]->tick(bb, ctx);

    if (status == TickStatus::SUCCESS) {
      index_ = 0;
      return TickStatus::SUCCESS;
    }
    if (status == TickStatus::RUNNING) {
      return TickStatus::RUNNING;
    }
    ++index_;
  }

  index_ = 0;
  return TickStatus::FAILURE;
}

void Selector::halt(Blackboard & bb)
{
  halt_all(children_, bb);
  index_ = 0;
}

// ---------------------------------------------------------------------------
// ReactiveSelector（无记忆）
// ---------------------------------------------------------------------------
ReactiveSelector::ReactiveSelector(std::string name, std::vector<NodePtr> children)
: Node(std::move(name)), children_(take(std::move(children)))
{
}

const Node * ReactiveSelector::child_at(std::size_t index) const { return at(children_, index); }

const Node * ReactiveSelector::active_child() const
{
  return running_child_ == kNoChild ? nullptr : at(children_, running_child_);
}

std::optional<std::size_t> ReactiveSelector::running_index() const
{
  if (running_child_ == kNoChild) {
    return std::nullopt;
  }
  return running_child_;
}

TickStatus ReactiveSelector::tick(Blackboard & bb, const TickContext & ctx)
{
  for (std::size_t i = 0; i < children_.size(); ++i) {
    const TickStatus status = children_[i]->tick(bb, ctx);

    if (status == TickStatus::RUNNING) {
      // 抢占的核心：这一 tick 由子节点 i 接管，之前 RUNNING 的子节点必须被 halt。
      // halt 一路递归下去，最终会 cancel 掉在途的 Action goal。
      //
      // 注意这里的顺序：**先** tick 新的子节点、**再** halt 旧的。
      // 反过来（先 halt 再 tick）会出现"这一 tick 由旧节点收尾、但已经被停掉"的
      // 状态，对异步动作来说等于把刚提交的 goal 立刻取消。
      if (running_child_ != kNoChild && running_child_ != i) {
        children_[running_child_]->halt(bb);
      }
      running_child_ = i;
      return TickStatus::RUNNING;
    }

    if (status == TickStatus::SUCCESS) {
      // 高优先级分支自己完成了 —— 同样要停掉之前那个 RUNNING 的兄弟节点，
      // 否则它会在后台继续跑（对异步动作就是"goal 没人管的还在动"）。
      if (running_child_ != kNoChild && running_child_ != i) {
        children_[running_child_]->halt(bb);
      }
      running_child_ = kNoChild;
      return TickStatus::SUCCESS;
    }
    // FAILURE -> 试下一个
  }

  if (running_child_ != kNoChild) {
    children_[running_child_]->halt(bb);
    running_child_ = kNoChild;
  }
  return TickStatus::FAILURE;
}

void ReactiveSelector::halt(Blackboard & bb)
{
  halt_all(children_, bb);
  running_child_ = kNoChild;
}

// ---------------------------------------------------------------------------
// Retry
// ---------------------------------------------------------------------------
Retry::Retry(std::string name, NodePtr child, unsigned max_attempts)
: Node(std::move(name)), child_(std::move(child)), max_attempts_(max_attempts)
{
  if (!child_) {
    throw std::invalid_argument("Retry 需要非空子节点");
  }
  if (max_attempts_ == 0U) {
    // 0 次尝试是"永远不执行"，这从来不是调用方想要的，只可能是漏填。
    // 静默当成 1 会掩盖配置错误；抛出去让它当场暴露。
    throw std::invalid_argument("Retry 的 max_attempts 必须 >= 1（它是总尝试次数）");
  }
}

const Node * Retry::child_at(std::size_t index) const { return index == 0 ? child_.get() : nullptr; }

TickStatus Retry::tick(Blackboard & bb, const TickContext & ctx)
{
  if (exhausted()) {
    // 已经耗尽：**不再** tick 子节点。
    // P0 要求的"第 3 次不再进入恢复分支"就是这一行保证的。
    set_reason("RETRY_EXHAUSTED");
    return TickStatus::FAILURE;
  }

  const TickStatus status = child_->tick(bb, ctx);

  if (status == TickStatus::SUCCESS) {
    attempts_ = 0;
    clear_reason();
    return TickStatus::SUCCESS;
  }

  if (status == TickStatus::RUNNING) {
    return TickStatus::RUNNING;
  }

  // 子节点失败：计入一次尝试。
  ++attempts_;

  if (attempts_ >= max_attempts_) {
    set_reason("RETRY_EXHAUSTED");
    return TickStatus::FAILURE;
  }

  // 还有次数：**先 halt 子节点**再要求下一轮。
  // 不 halt 的话，有记忆的子节点（Sequence/Selector）会停在失败处，
  // 下一次 tick 变成"接着上次失败的地方"，而不是"重来一遍"。
  child_->halt(bb);
  set_reason("RETRYING");
  return TickStatus::RUNNING;
}

void Retry::halt(Blackboard & bb)
{
  child_->halt(bb);
  attempts_ = 0;
}

// ---------------------------------------------------------------------------
// Timeout
// ---------------------------------------------------------------------------
Timeout::Timeout(std::string name, NodePtr child, double timeout_s)
: Node(std::move(name)), child_(std::move(child)), timeout_s_(timeout_s)
{
  if (!child_) {
    throw std::invalid_argument("Timeout 需要非空子节点");
  }
  if (timeout_s_ < 0.0) {
    throw std::invalid_argument("Timeout 的 timeout_s 不能为负");
  }
}

const Node * Timeout::child_at(std::size_t index) const { return index == 0 ? child_.get() : nullptr; }

TickStatus Timeout::tick(Blackboard & bb, const TickContext & ctx)
{
  if (!started_) {
    started_ = true;
    started_at_s_ = ctx.now_s;
  }

  // 预算为 0 表示"完全不许跑"。直接 halt + FAILURE，不给子节点任何一次 tick ——
  // 否则某个子节点会在自己第一次 tick 里就产生副作用（提交 goal），
  // 而那次副作用已经超出预算了。
  const bool expired = timeout_s_ <= 0.0 || (ctx.now_s - started_at_s_) > timeout_s_ + kEps;

  if (expired) {
    child_->halt(bb);
    started_ = false;
    timed_out_ = true;
    set_reason("TIMEOUT");
    return TickStatus::FAILURE;
  }

  return child_->tick(bb, ctx);
}

void Timeout::halt(Blackboard & bb)
{
  child_->halt(bb);
  started_ = false;
  timed_out_ = false;
  clear_reason();
}
}  // namespace nvwa::mission
