// Offline replay of the B132 tower-card display state machine.
//
// Input: the per-frame displayed card rows exported from one recorded session
// (`python3 scripts/b132_flicker_audit.py <debug dir> --cards cards.tsv`), fed
// in `sequence` order exactly as the node feeds its own frames. The tool runs
// the real `nvwa::b132::CardDisplayStability` header and reports before/after
// flicker metrics. It is an instrument for recorded data, not a sensor model:
// there is no ground truth here, so every number is an observation.
//
// Build:
//   g++ -std=c++17 -O2 -I/usr/include/eigen3 -Invwa_common/include \
//     nvwa_common/test/b132_card_replay.cpp -o build/b132_pair_replay/card
// Run:
//   build/b132_pair_replay/card cards.tsv [--appear N] [--disappear M]
//        [--max-hold-ms X] [--stale-gap-ms Y] [--window SEQ0 SEQ1]
#include <nvwa_common/b132_card_stability.hpp>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <vector>

namespace {
struct CardRow {
  long long sequence = 0, stamp = 0;
  unsigned long long id = 0;
  bool observed_only = false, current = false;
  double box[4] = {0, 0, 0, 0};
  std::string code;
};
struct Frame {
  long long sequence = 0, stamp = 0;
  std::vector<CardRow> cards;
};
// Flicker accounting for one display policy over the recorded frames.
struct Tally {
  long long frames = 0, shown_frames = 0, presence_transitions = 0;
  long long held_frames = 0, held_max_age_ms = 0;
  double count_sum = 0., count_sq = 0.;
  std::map<unsigned long long, long long> appear, disappear;
  std::set<unsigned long long> previous;
  // Lengths of the consecutive stretches with no card on screen.
  std::map<int, int> off_runs;
  int off_run = 0;
  long long object_events() const {
    long long n = 0;
    for (const auto& kv : appear) n += kv.second;
    for (const auto& kv : disappear) n += kv.second;
    return n;
  }
  long long flickering_objects() const {
    long long n = 0;
    for (const auto& kv : appear) {
      const auto d = disappear.find(kv.first);
      if (d != disappear.end() && d->second > 0 && kv.second > 0) ++n;
    }
    return n;
  }
  void observe(long long stamp, std::vector<unsigned long long> ids) {
    (void)stamp;
    std::sort(ids.begin(), ids.end());
    ids.erase(std::unique(ids.begin(), ids.end()), ids.end());
    const std::set<unsigned long long> now(ids.begin(), ids.end());
    ++frames;
    count_sum += double(now.size());
    count_sq += double(now.size()) * double(now.size());
    if (!now.empty()) ++shown_frames;
    if (bool(now.size()) != bool(previous.size())) ++presence_transitions;
    if (now.empty()) ++off_run;
    else if (off_run) { ++off_runs[off_run]; off_run = 0; }
    if (frames > 1) {
      for (auto id : now) if (!previous.count(id)) ++appear[id];
      for (auto id : previous) if (!now.count(id)) ++disappear[id];
    }
    previous = now;
  }
  void report(const char* label) const {
    const double mean = frames ? count_sum / double(frames) : 0.;
    const double var = frames ? count_sq / double(frames) - mean * mean : 0.;
    std::cout << label << " off_runs=" << [&]() {
      int n = 0;
      for (const auto& kv : off_runs) n += kv.second;
      return n;
    }() << " off_run_lengths=[";
    for (const auto& kv : off_runs)
      for (int k = 0; k < kv.second; ++k) std::cout << kv.first << ",";
    std::cout << "]\n" << label << ": frames=" << frames << " shown_frames=" << shown_frames
              << " presence_transitions=" << presence_transitions
              << " object_events=" << object_events()
              << " flickering_objects=" << flickering_objects()
              << " mean_count=" << mean << " count_std=" << (var > 0 ? std::sqrt(var) : 0.)
              << " held_frames=" << held_frames << " held_max_age_ms=" << held_max_age_ms
              << "\n";
  }
};
}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::cerr << "usage: card <cards.tsv> [--appear N] [--disappear M]"
                 " [--max-hold-ms X] [--stale-gap-ms Y] [--window SEQ0 SEQ1]\n";
    return 2;
  }
  const std::string path = argv[1];
  nvwa::b132::CardStabilityRule rule;
  long long window0 = -1, window1 = -1;
  for (int i = 2; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> long long { return i + 1 < argc ? std::atoll(argv[++i]) : 0; };
    if (a == "--appear") rule.appear_frames = int(next());
    else if (a == "--disappear") rule.disappear_frames = int(next());
    else if (a == "--max-hold-ms") rule.max_hold_ns = next() * 1000000LL;
    else if (a == "--stale-gap-ms") rule.stale_gap_ns = next() * 1000000LL;
    else if (a == "--window") { window0 = next(); window1 = next(); }
    else { std::cerr << "unknown argument " << a << "\n"; return 2; }
  }
  std::ifstream in(path);
  if (!in) { std::cerr << "cannot open " << path << "\n"; return 2; }
  std::vector<Frame> frames;
  std::string line;
  std::getline(in, line);  // header
  while (std::getline(in, line)) {
    if (line.empty()) continue;
    std::stringstream ss(line);
    std::string cell;
    std::vector<std::string> cols;
    while (std::getline(ss, cell, '\t')) cols.push_back(cell);
    // A trailing tab (no layer code on an empty frame row) yields one field less.
    while (cols.size() < 10) cols.push_back(std::string());
    CardRow r;
    r.sequence = std::atoll(cols[0].c_str());
    r.stamp = std::atoll(cols[1].c_str());
    r.id = std::strtoull(cols[2].c_str(), nullptr, 10);
    r.observed_only = cols[3] == "true";
    r.current = cols[4] == "true";
    for (int k = 0; k < 4; ++k) r.box[k] = std::atof(cols[5 + k].c_str());
    r.code = cols[9];
    if (frames.empty() || frames.back().sequence != r.sequence) {
      Frame f;
      f.sequence = r.sequence;
      f.stamp = r.stamp;
      frames.push_back(f);
    }
    // id 0 is the exporter's "this frame had no displayed card" marker.
    if (r.id != 0) frames.back().cards.push_back(r);
  }
  std::stable_sort(frames.begin(), frames.end(),
                   [](const Frame& a, const Frame& b) { return a.sequence < b.sequence; });

  Tally before, after;
  nvwa::b132::CardDisplayStability stability;
  stability.setRule(rule);
  long long suppressed = 0, held_cards = 0;
  std::map<unsigned long long, long long> suppressed_by_id;
  std::vector<std::pair<long long, unsigned long long>> delayed;
  for (const auto& f : frames) {
    std::vector<nvwa::TowerDisplayResult> shown;
    for (const auto& c : f.cards) {
      nvwa::TowerDisplayResult t;
      t.value.id = c.id;
      for (int k = 0; k < 4; ++k) t.value.box[k] = c.box[k];
      t.value.type = c.code + " PARTIAL";
      t.value.action = "NO_ACT";
      t.value.current = c.current;
      t.value.observed_pair_only = c.observed_only;
      shown.push_back(t);
    }
    const auto after_list = stability.update(shown, f.stamp);
    std::vector<unsigned long long> before_ids, after_ids;
    for (const auto& c : f.cards) before_ids.push_back(c.id);
    int held_here = 0;
    long long held_age = 0;
    for (const auto& t : after_list) {
      after_ids.push_back(t.value.id);
      if (t.card_hysteresis == "HELD") {
        ++held_here;
        ++held_cards;
        held_age = std::max(held_age, (long long)t.card_hold_age_ms);
      }
      // A held card must never present itself as current evidence.
      if (t.held && (t.value.current || t.value.anchor_valid ||
                     t.value.metric_full_observed || t.value.observed_slot_tracks[0] ||
                     t.value.measured_slot_tracks[0] || t.value.action != "NO_ACT")) {
        std::cerr << "INVARIANT: held card carries current evidence at seq " << f.sequence << "\n";
        return 1;
      }
    }
    before.observe(f.stamp, before_ids);
    after.observe(f.stamp, after_ids);
    after.held_frames += held_here;
    after.held_max_age_ms = std::max(after.held_max_age_ms, held_age);
    // Recorded cards the hysteresis did not show in their own frame.
    std::set<unsigned long long> aset(after_ids.begin(), after_ids.end());
    for (auto id : before_ids) {
      if (aset.count(id)) continue;
      ++suppressed;
      ++suppressed_by_id[id];
      delayed.emplace_back(f.sequence, id);
    }
    if (window0 >= 0 && f.sequence >= window0 && f.sequence <= window1) {
      std::sort(before_ids.begin(), before_ids.end());
      std::sort(after_ids.begin(), after_ids.end());
      std::cout << "seq " << f.sequence << " before=[";
      for (size_t i = 0; i < before_ids.size(); ++i) std::cout << (i ? "," : "") << before_ids[i];
      std::cout << "] after=[";
      for (size_t i = 0; i < after_ids.size(); ++i) std::cout << (i ? "," : "") << after_ids[i];
      std::cout << "]";
      for (const auto& t : after_list)
        std::cout << " | " << t.value.id
                  << (t.card_hysteresis.empty() ? "?" : (t.card_hysteresis == "HELD" ? "HELD" : "CURRENT"))
                  << " age=" << t.card_hold_age_ms << "ms"
                  << " votes=" << t.card_votes_fresh << "/" << t.card_votes_missing
                  << " cat=" << t.visual_category
                  << " current=" << (t.value.current ? 1 : 0)
                  << " held=" << (t.held ? 1 : 0);
      std::cout << "\n";
    }
  }
  // Was a card that the appear vote suppressed in its own frame shown later?
  // Delayed (shown again later) and hidden-for-good are reported separately so
  // no real loss is hidden inside an aggregate.
  long long delayed_cards = 0, hidden_cards = 0;
  for (const auto& d : delayed) {
    bool later = false;
    for (size_t k = 0; k < frames.size() && !later; ++k) {
      if (frames[k].sequence <= d.first) continue;
      for (const auto& c : frames[k].cards) if (c.id == d.second) { later = true; break; }
    }
    if (later) ++delayed_cards; else ++hidden_cards;
  }
  if (before.off_run) { ++before.off_runs[before.off_run]; before.off_run = 0; }
  if (after.off_run) { ++after.off_runs[after.off_run]; after.off_run = 0; }
  std::cout << "rule: appear_frames=" << rule.appear_frames
            << " disappear_frames=" << rule.disappear_frames
            << " max_hold_ms=" << rule.max_hold_ns / 1000000LL
            << " stale_gap_ms=" << rule.stale_gap_ns / 1000000LL << "\n";
  before.report("BEFORE");
  after.report("AFTER ");
  std::cout << "suppressed_observed_cards=" << suppressed
            << " delayed_cards=" << delayed_cards
            << " hidden_cards=" << hidden_cards
            << " held_card_frames=" << held_cards << "\n";
  std::cout << "suppressed_by_id:";
  for (const auto& kv : suppressed_by_id) std::cout << " " << kv.first << "=" << kv.second;
  std::cout << "\n";
  if (!delayed.empty()) {
    std::cout << "first delayed/hidden cards:";
    for (size_t i = 0; i < delayed.size() && i < 20; ++i)
      std::cout << " (seq " << delayed[i].first << ",id" << delayed[i].second << ")";
    std::cout << "\n";
  }
  return 0;
}
