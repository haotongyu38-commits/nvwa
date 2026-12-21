// Unit tests for the B132 tower-card display hysteresis.
//
// The rule is a DISPLAY rule: it decides when a card with no current evidence
// stays on screen. It must never turn a hold into a measurement, must expire,
// and must cancel the moment fresh evidence arrives.
#include <nvwa_common/b132_card_stability.hpp>
#include <cassert>
#include <iostream>
using namespace nvwa;
using namespace nvwa::b132;
namespace {
// 30 Hz, the frame period measured on the recorded session (p50 33.35 ms).
constexpr int64_t kFrame = 33350000LL;
TowerDisplayResult card(uint64_t id, double x, double y, bool observed_only,
                        const std::string& code = "RR") {
  TowerDisplayResult t;
  t.value.id = id;
  t.value.box = {x, y, x + 100., y + 200.};
  t.value.type = code + " PARTIAL";
  t.value.action = "NO_ACT";
  t.value.current = true;
  t.value.observed_pair_only = observed_only;
  t.value.anchor = {0.1, 0.2, 1.5};
  t.value.anchor_valid = true;
  t.value.observed_slot_tracks[0] = 11;
  t.value.observed_slot_tracks[1] = 12;
  t.value.measured_slot_tracks[0] = 11;
  t.value.metric_full_observed = true;
  t.visual_category = "COMPLETE";
  return t;
}
void assertHeldOnly(const TowerDisplayResult& t) {
  // A hold is never evidence.
  assert(t.held);
  assert(!t.value.current);
  assert(!t.value.anchor_valid);
  assert(!t.value.metric_full_observed);
  assert(t.value.observed_slot_tracks[0] == 0);
  assert(t.value.measured_slot_tracks[0] == 0);
  assert(t.value.action == "NO_ACT");
  assert(t.visual_category == "HISTORY");
  assert(t.value.missing_slot_state == "CARD_DISPLAY_HOLD");
  assert(t.value.raw_veto_sources.find("CARD_DISPLAY_HOLD") != std::string::npos);
  assert(t.card_hysteresis == "HELD");
  assert(t.card_hold_age_ms >= 0);
}
}  // namespace

int main() {
  // 1. A pairing-only card needs 2 consecutive fresh frames to appear.
  {
    CardDisplayStability s;
    int64_t t0 = 1000 * kFrame;
    assert(s.update({card(20, 10, 10, true)}, t0).empty());
    const auto shown = s.update({card(20, 10, 10, true)}, t0 + kFrame);
    assert(shown.size() == 1);
    assert(shown[0].value.id == 20 && !shown[0].held);
    assert(shown[0].card_hysteresis == "CURRENT");
    assert(shown[0].card_hold_age_ms == 0);
    assert(shown[0].card_votes_fresh == 2 && shown[0].card_votes_missing == 0);
    std::cout << "PASS appear vote for pairing-only cards\n";
  }
  // 2. A CAD-backed card is shown at once: it is a measurement, not a pairing.
  {
    CardDisplayStability s;
    const auto shown = s.update({card(30, 10, 10, false)}, 1000 * kFrame);
    assert(shown.size() == 1 && shown[0].value.id == 30 && !shown[0].held);
    assert(shown[0].card_votes_fresh == 1);
    std::cout << "PASS CAD-backed card is not delayed\n";
  }
  // 3. A displayed card is held through 3 missing frames, gone on the 4th.
  {
    CardDisplayStability s;  // appear=2 disappear=4 max_hold=150ms
    const int64_t t0 = 1000 * kFrame;
    for (int i = 0; i < 2; ++i) s.update({card(40, 10, 10, true)}, t0 + i * kFrame);
    assert(s.update({card(40, 10, 10, true)}, t0 + 2 * kFrame).size() == 1);
    int64_t t = t0 + 2 * kFrame;
    for (int miss = 1; miss <= 3; ++miss) {
      t += kFrame;
      const auto held = s.update({}, t);
      assert(held.size() == 1);
      assertHeldOnly(held[0]);
      assert(held[0].value.id == 40);
      assert(held[0].card_hold_age_ms == (miss * kFrame) / 1000000LL);
      assert(held[0].card_votes_missing == miss);
      assert(held[0].card_votes_fresh == 0);
    }
    t += kFrame;
    assert(s.update({}, t).empty());  // 4th consecutive miss hides the card
    std::cout << "PASS bounded hold, age in evidence, 4th miss removes the card\n";
  }
  // 4. The age limit is independent of the frame count: at 60 ms per frame the
  //    hold expires on the age, not on the 4th miss.
  {
    CardDisplayStability s;
    const int64_t t0 = 1000 * kFrame;
    s.update({card(50, 10, 10, false)}, t0);
    assert(s.update({}, t0 + 60000000LL).size() == 1);            // 60 ms  -> held
    assert(s.update({}, t0 + 120000000LL).size() == 1);           // 120 ms -> held
    assert(s.update({}, t0 + 180000000LL).empty());               // 180 > 150 ms
    std::cout << "PASS hold expires on the age limit\n";
  }
  // 5. A new pairing-only identity waits behind a bounded measured hold.
  // A new measured identity can replace that hold immediately.
  {
    CardDisplayStability s;
    const int64_t t0 = 1000 * kFrame;
    s.update({card(60, 10, 10, false)}, t0);
    const auto held = s.update({}, t0 + kFrame);
    assert(held.size() == 1 && held[0].card_hysteresis == "HELD");
    for(int frame=2;frame<4;++frame){
      const auto waiting=s.update({card(61,12,11,true)},t0+frame*kFrame);
      assert(waiting.size()==1&&waiting[0].value.id==60&&waiting[0].held);
    }
    const auto fresh=s.update({card(61,12,11,true)},t0+4*kFrame);
    assert(fresh.size()==1&&fresh[0].value.id==61&&!fresh[0].held);
    assert(fresh[0].card_hysteresis=="CURRENT");
    CardDisplayStability measured;
    measured.update({card(62,10,10,false)},t0);
    measured.update({},t0+kFrame);
    const auto replacement=measured.update({card(63,12,11,false)},t0+2*kFrame);
    assert(replacement.size()==1&&replacement[0].value.id==63&&!replacement[0].held);
    std::cout<<"PASS pairing vote behind bounded hold and immediate measured replacement\n";
  }
  // 6. The same identity observed fresh again replaces the hold; a changed
  //    layer code is a contradiction and the fresh card wins.
  {
    CardDisplayStability s;
    const int64_t t0 = 1000 * kFrame;
    s.update({card(70, 10, 10, false, "RR")}, t0);
    assert(s.update({}, t0 + kFrame)[0].card_hysteresis == "HELD");
    const auto back = s.update({card(70, 11, 10, false, "RR")}, t0 + 2 * kFrame);
    assert(back.size() == 1 && back[0].card_hysteresis == "CURRENT");
    assert(back[0].card_hold_age_ms == 0 && !back[0].held);
    assert(s.update({}, t0 + 3 * kFrame)[0].card_hysteresis == "HELD");
    const auto changed = s.update({card(70, 11, 10, false, "RB")}, t0 + 4 * kFrame);
    assert(changed.size() == 1 && changed[0].card_hysteresis == "CURRENT");
    assert(changed[0].value.type == "RB PARTIAL");
    std::cout << "PASS same-identity return and structure contradiction\n";
  }
  // 7. STALE: a gap longer than the stale limit discards the vote memory, so a
  //    held card is never resurrected and the appear vote restarts.
  {
    CardDisplayStability s;
    const int64_t t0 = 1000 * kFrame;
    s.update({card(80, 10, 10, false)}, t0);
    assert(s.update({}, t0 + kFrame).size() == 1);  // held, in time
    // The pipeline stalls for 400 ms (> 250 ms stale limit).
    assert(s.update({}, t0 + 400000000LL).empty());
    assert(s.size() == 0);
    // Fresh evidence after the stall is a new observation for the appear vote.
    assert(s.update({card(80, 10, 10, true)}, t0 + 433500000LL).empty());
    assert(s.update({card(80, 10, 10, true)}, t0 + 467000000LL).size() == 1);
    std::cout << "PASS stale gap discards votes and does not resurrect a hold\n";
  }
  // 8. An unusable or non-monotonic stamp drops the votes and emits nothing
  //    held (UNKNOWN, not a guess).
  {
    CardDisplayStability s;
    const int64_t t0 = 1000 * kFrame;
    s.update({card(90, 10, 10, false)}, t0);
    assert(s.update({}, 0).empty());
    assert(s.size() == 0);
    s.update({card(90, 10, 10, false)}, t0);
    assert(s.update({}, t0 - kFrame).empty());  // clock went backwards
    assert(s.size() == 0);
    std::cout << "PASS invalid or non-monotonic stamp resets to UNKNOWN\n";
  }
  // 9. Two objects: holding one must not swallow or duplicate the other, and
  //    the output is ordered by identity.
  {
    CardDisplayStability s;
    const int64_t t0 = 1000 * kFrame;
    s.update({card(112, 300, 10, false), card(110, 10, 10, false)}, t0);
    auto shown = s.update({card(112, 300, 10, false), card(110, 10, 10, false)}, t0 + kFrame);
    assert(shown.size() == 2 && shown[0].value.id == 110 && shown[1].value.id == 112);
    shown = s.update({card(112, 300, 10, false)}, t0 + 2 * kFrame);
    assert(shown.size() == 2);
    assert(shown[0].value.id == 110 && shown[0].held);
    assert(shown[1].value.id == 112 && !shown[1].held);
    std::cout << "PASS per-identity holds, bounded and ordered\n";
  }
  // 10. A card held by an earlier stage is passed through untouched: this rule
  //     never re-times an existing hold or turns it into current evidence.
  {
    CardDisplayStability s;
    const int64_t t0 = 1000 * kFrame;
    s.update({card(120, 10, 10, false)}, t0);
    auto earlier = card(120, 10, 10, false);
    earlier.held = true;
    earlier.value.current = false;
    earlier.card_hysteresis = "HELD";
    earlier.card_hold_age_ms = 500;
    const auto shown = s.update({earlier}, t0 + kFrame);
    assert(shown.size() == 1 && shown[0].card_hold_age_ms == 500);
    std::cout << "PASS earlier-stage holds pass through unchanged\n";
  }
  // 11. The rule numbers are the documented ones, so a silent change to them
  //     cannot pass this test.
  {
    CardDisplayStability s;
    assert(s.rule().appear_frames == 2);
    assert(s.rule().disappear_frames == 4);
    assert(s.rule().max_hold_ns == 150000000LL);
    assert(s.rule().stale_gap_ns == 250000000LL);
    std::cout << "PASS documented rule numbers\n";
  }
  std::cout << "PASS B132 card display hysteresis (appear, hold, expiry, cancel, stale)\n";
  return 0;
}
