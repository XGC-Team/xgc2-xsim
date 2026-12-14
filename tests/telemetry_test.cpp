#include "io/telemetry_rates.hpp"
#include "sensors/cadence.hpp"
#include <cassert>
#include <iostream>
#include <vector>

using namespace xsim;
using Json = nlohmann::json;

int main() {
  const TelemetryRates defaults;
  const Json expected{{"localization", 125}, {"local", 100}, {"imu", 100},
                      {"imu_raw", 30}, {"state", 1}, {"extended_state", 1},
                      {"target", 10}};
  assert(defaults.json() == expected);
  const auto changed = defaults.patched({{"localization", 500}, {"local", 15}, {"imu_raw", 0}});
  assert(changed.json().at("localization") == 500 && changed.json().at("local") == 15);
  assert(changed.json().at("imu") == 100 && changed.json().at("imu_raw") == 0);
  const auto lowered_imu = defaults.patched({{"imu", 30}});
  assert(lowered_imu.json().at("imu") == 30 && lowered_imu.json().at("local") == 100);
  assert(changed.caps(8000000).at("localization") == 125);
  assert(changed.caps(8000000).at("local") == 15);
  assert(changed.caps(8000000).at("imu_raw") == 0);
  assert(defaults.json() == expected);

  for (const auto &invalid : std::vector<Json>{
           nullptr, Json::array(), {{"unknown", 10}}, {{"vrpn", 125}}, {{"imu", true}},
           {{"imu", "30"}}, {{"imu", nullptr}}, {{"imu", -1}},
           {{"imu", 1001}}, {{"imu", 1e-20}},
           {{"local", 15}, {"localization", std::numeric_limits<double>::infinity()}},
           {{"imu", std::numeric_limits<double>::quiet_NaN()}}}) {
    bool rejected = false;
    try { (void)defaults.patched(invalid); }
    catch (const std::invalid_argument &) { rejected = true; }
    assert(rejected && defaults.json() == expected);
  }

  // All channels share the source frames, while preserving their own phases.
  TelemetrySchedule schedule;
  std::array<size_t, TelemetryRates::count> counts{};
  for (int64_t stamp = 0; stamp < 10000000000LL; stamp += 8000000)
    for (size_t i = 0; i < counts.size(); ++i)
      if (schedule.due(TelemetryGroup(i), stamp, defaults)) ++counts[i];
  assert((counts == std::array<size_t, TelemetryRates::count>{1250, 1000, 1000, 300, 10, 10, 100}));

  // A 30 Hz request on a 100 Hz source must not drift down to 25 Hz.
  TelemetrySchedule noninteger;
  const auto local30 = defaults.patched({{"local", 30}});
  size_t local_count = 0;
  for (int64_t stamp = 0; stamp < 10000000000LL; stamp += 10000000)
    if (noninteger.due(TelemetryGroup::Local, stamp, local30)) ++local_count;
  assert(local_count == 300);

  // Snapshot jitter must not make a same-frequency output skip fresh frames.
  // Different provider start times still use the world's snapshot phase.
  const int64_t epoch = 1700000000000000123LL;
  TelemetrySchedule jittered(epoch), later(epoch);
  for (int64_t n = 1; n <= 12; ++n) {
    const auto stamp = epoch + n * 8000000 + (n % 2 ? 1900000 : 100000);
    assert(jittered.due(TelemetryGroup::Localization, stamp, defaults));
    assert(!jittered.due(TelemetryGroup::Localization, stamp, defaults));
    if (n >= 3) assert(later.due(TelemetryGroup::Localization, stamp, defaults));
  }

  TelemetrySchedule limited;
  size_t high_count = 0, disabled_count = 0;
  for (int64_t stamp = 0; stamp < 1000000000; stamp += 8000000) {
    high_count += limited.due(TelemetryGroup::Localization, stamp, changed);
    disabled_count += limited.due(TelemetryGroup::RawImu, stamp, changed);
  }
  assert(high_count == 125 && disabled_count == 0);

  TelemetrySchedule paused;
  assert(paused.due(TelemetryGroup::Local, 0, defaults));
  assert(!paused.due(TelemetryGroup::Local, 0, defaults));
  assert(!paused.due(TelemetryGroup::Local, 0, changed));
  assert(paused.due(TelemetryGroup::Local, 8000000, changed));
  assert(!paused.due(TelemetryGroup::Local, 8000000, changed));
  assert(!paused.due(TelemetryGroup::Local, 16000000, changed));

  // Skipped source frames yield one current sample, never a burst of backfill.
  TelemetrySchedule delayed;
  assert(delayed.due(TelemetryGroup::Local, 0, defaults));
  assert(delayed.due(TelemetryGroup::Local, 2000000000, defaults));
  assert(!delayed.due(TelemetryGroup::Local, 2000000000, defaults));
  assert(!delayed.due(TelemetryGroup::Local, 2000000001, defaults));

  // Each Entity owns its schedule; resetting a generation does not affect peers.
  TelemetrySchedule one, two;
  assert(one.due(TelemetryGroup::Imu, 1000000000, defaults));
  assert(two.due(TelemetryGroup::Imu, 1000000000, defaults));
  one.reset();
  assert(one.due(TelemetryGroup::Imu, 1000000000, defaults));
  assert(!two.due(TelemetryGroup::Imu, 1000000000, defaults));
  one.reset();
  assert(one.due(TelemetryGroup::Imu, 0, defaults));
  assert(!one.due(TelemetryGroup::Imu, 0, defaults));

  const auto maximum = std::numeric_limits<int64_t>::max();
  TelemetrySchedule ending;
  assert(ending.due(TelemetryGroup::Localization, maximum - 8000000, defaults));
  assert(ending.due(TelemetryGroup::Localization, maximum, defaults));
  assert(!ending.due(TelemetryGroup::Localization, maximum, defaults));
  ending.reset();
  assert(ending.due(TelemetryGroup::Localization, maximum, defaults));
  assert(!ending.due(TelemetryGroup::Localization, maximum, defaults));

  const int64_t period = defaults.periods[size_t(TelemetryGroup::Localization)];
  const int64_t t0 = 1000000000000LL;
  TelemetrySchedule future(t0);
  const auto before = t0 - 3000000;
  assert(future.due(TelemetryGroup::Localization, before, defaults));
  assert(!future.due(TelemetryGroup::Localization, before + 1, defaults));
  assert(future.due(TelemetryGroup::Localization, t0, defaults));
  assert(!future.due(TelemetryGroup::Localization, t0 + period - 1, defaults));
  assert(future.due(TelemetryGroup::Localization, t0 + period, defaults));

  TelemetrySchedule late(t0);
  assert(late.due(TelemetryGroup::Localization, t0, defaults));
  assert(late.due(TelemetryGroup::Localization, t0 + 5 * period + 10, defaults));
  assert(!late.due(TelemetryGroup::Localization, t0 + 5 * period + 11, defaults));
  assert(!late.due(TelemetryGroup::Localization, t0 + 6 * period - 1, defaults));
  assert(late.due(TelemetryGroup::Localization, t0 + 6 * period, defaults));

  const int64_t epoch_a = 1700000000000000000LL;
  const int64_t epoch_b = epoch_a + 123456789LL;
  const int64_t shared = 1699999999990000000LL;
  TelemetrySchedule phase_a(shared), phase_b(shared), raw_a(epoch_a), raw_b(epoch_b);
  bool raw_differs = false;
  for (int n = 0; n < 40; ++n) {
    const auto stamp = epoch_a + n * (period / 2) + 1000;
    assert(phase_a.due(TelemetryGroup::Localization, stamp, defaults) ==
           phase_b.due(TelemetryGroup::Localization, stamp, defaults));
    raw_differs = raw_differs ||
        (raw_a.due(TelemetryGroup::Localization, stamp, defaults) !=
         raw_b.due(TelemetryGroup::Localization, stamp, defaults));
  }
  assert(raw_differs);
  assert(sampling_phase_ns(nullptr, epoch_a) == epoch_a);
  assert(sampling_phase_ns(&shared, epoch_b) == shared);
  bool negative = false;
  try { TelemetrySchedule rejected(-1); }
  catch (const std::invalid_argument &) { negative = true; }
  assert(negative);
  const int64_t minus = -1;
  negative = false;
  try { (void)sampling_phase_ns(&minus, epoch_a); }
  catch (const std::invalid_argument &) { negative = true; }
  assert(negative);
  TelemetrySchedule phased_end(maximum - period);
  assert(phased_end.due(TelemetryGroup::Localization, maximum - period / 2, defaults));
  assert(phased_end.due(TelemetryGroup::Localization, maximum, defaults));
  assert(!phased_end.due(TelemetryGroup::Localization, maximum, defaults));

  // Default 5 ms output grid with single-authority 100 Hz local + 100 Hz imu:
  // local and imu hit exact 10.0 ms intervals (zero jitter), untouched defaults stay verbatim,
  // and canonical 125 Hz localization emits at exact 125.0 Hz mean rate with repeating
  // 40 ms-cycle intervals {10, 10, 5, 10, 5} ms on the 5 ms snapshot grid.
  {
    assert(defaults.caps(5000000) == Json({{"localization", 125}, {"local", 100}, {"imu", 100},
                                           {"imu_raw", 30}, {"state", 1}, {"extended_state", 1},
                                           {"target", 10}}));
    TelemetrySchedule grid5(0);
    std::array<size_t, TelemetryRates::count> counts5{};
    std::vector<int64_t> local_stamps, imu_stamps, loc_stamps;
    for (int64_t stamp = 0; stamp < 10000000000LL; stamp += 5000000) {
      for (size_t i = 0; i < counts5.size(); ++i) {
        if (grid5.due(TelemetryGroup(i), stamp, defaults)) {
          ++counts5[i];
          if (i == size_t(TelemetryGroup::Local)) local_stamps.push_back(stamp);
          if (i == size_t(TelemetryGroup::Imu)) imu_stamps.push_back(stamp);
          if (i == size_t(TelemetryGroup::Localization)) loc_stamps.push_back(stamp);
        }
      }
    }
    assert((counts5 == std::array<size_t, TelemetryRates::count>{1250, 1000, 1000, 300, 10, 10, 100}));
    for (size_t i = 1; i < local_stamps.size(); ++i)
      assert(local_stamps[i] - local_stamps[i - 1] == 10000000);
    for (size_t i = 1; i < imu_stamps.size(); ++i)
      assert(imu_stamps[i] - imu_stamps[i - 1] == 10000000);
    const std::array<int64_t, 5> expected_loc_deltas{10000000, 10000000, 5000000, 10000000, 5000000};
    for (size_t i = 1; i < loc_stamps.size(); ++i)
      assert(loc_stamps[i] - loc_stamps[i - 1] == expected_loc_deltas[(i - 1) % expected_loc_deltas.size()]);
  }

  std::cout << "PASS: telemetry rates, absolute cadence, source cap, pause, reset, and overflow\n";
}
