#pragma once
#include "commands.hpp"
#include "physics_clock.hpp"
#include <deque>
#include <exception>
#include <functional>
#include <list>
#include <thread>
#include <unordered_map>
#include <xgc2/chassis_hold/chassis_hold.hpp>

namespace xsim {
// The world owns chassis HOLD and provides its zero output and measured twists on the boundary's tick thread.
class World : private xgc2::chassis_hold::ZeroSink, private xgc2::chassis_hold::FeedbackSource {
public:
  // `instance` is the 32 hex digit incarnation of this world process; empty draws a random one.
  World(int64_t epoch, int64_t dt = 1000000, int64_t output = 5000000,
        unsigned catchup = 8, int64_t maximum_step = 10000000,
        std::string instance = {}, bool sync_wall_on_start = false);
  ~World();
  World(const World &) = delete;
  void submit(const Ticket &); // nonworld threads; continuous inputs coalesce
                               // by entity/type/time
  void submit_control(Entity &, const ControlSample &); // one input producer; newest ROS value only
  void wake(); // nonworld threads: have the world thread run a boundary now
  static bool wait(const Ticket &);
  void apply_commands(); // world owner only; initial setup before start does not tick HOLD
  void boundary(); // world owner only, also used by deterministic fixtures
  void advance();
  void advance(int64_t elapsed_ns); // explicit duration, world owner only
  Frame capture() const;    // world owner only (fixtures)
  static constexpr size_t frame_pool_size = 16;
  bool take_frame(std::shared_ptr<const Frame> &); // immutable shared output
  bool take_frame(Frame &); // fixture-only copy, outside the output lock
  // One output consumer waits for a frame or an explicit external wake.
  bool wait_frame(std::shared_ptr<const Frame> &);
  void wake_output();
  void start(); // once per World; returns after the first native boundary and output snapshot
  void stop();
  // Chassis HOLD (the xgc2-chassis-hold contract). The roster is the Scout and Mecanum entities, keyed by their
  // public ID; a removed entity keeps its HOLD state for its ID. HOLD refuses the entity's Velocity commands
  // in apply() and boundary() writes zero for every held entity. Engage closes admission immediately;
  // the tick applies releases and writes zero, including while the world is paused, on one thread only.
  xgc2::chassis_hold::ChassisHold &hold() { return hold_; }
  Metrics metrics;
  const int64_t epoch, dt, output_period;

private:
  struct Slot {
    std::shared_ptr<Entity> entity;
    size_t dense = 0;
    // In publication order: the next scheduled control, then the newest later successor.
    std::array<ControlSample, 2> pending_controls{};
    size_t pending_controls_count = 0;
  };
  struct SlotEntry {
    uint64_t id = 0;
    Slot slot;
  };
  struct HoldSample {
    uint64_t id;
    double linear, angular;
  };
  std::unordered_map<std::string, uint64_t> hold_ids_; // public ID -> entity ID of the roster
  std::vector<HoldSample> hold_samples_; // twists of the entities zeroed by this boundary's tick
  std::vector<SlotEntry> slots_;
  std::unordered_map<uint64_t, size_t> slot_index_;
  uint64_t consumed_control_revision_ = 0;
  size_t deferred_control_count_ = 0;
  std::vector<uint64_t> flight_ids_, scout_ids_, mecanum_ids_;
  BodyColumns bodies_;
  PlanarColumns scout_poses_, mecanum_poses_;
  std::vector<Flight> flights_;
  std::vector<uint8_t> flight_enabled_; // hot control gate, no entity/hash lookup
  std::vector<Scout> scouts_;
  std::vector<Mecanum> mecanums_;
  uint64_t next_id_ = 1, steps_ = 0, stepping_ = 0, revision_ = 0,
           emitted_revision_ = UINT64_MAX;
  int64_t emitted_stamp_ = -1;
  std::deque<Ticket> step_waiters_;
  int64_t time_, next_output_;
  unsigned catchup_;
  PhysicsClock physics_clock_;
  std::atomic<uint64_t> wake_revision_{0};
  std::atomic<uint64_t> control_revision_{0}; // paused-wait notification, not command ordering
  std::atomic<int64_t> wall_offset_ns_{0};
  std::mutex input_mutex_, output_mutex_;
  std::list<Ticket> inbox_, commands_;
  // All owners/control blocks are created once. Consumers may retain const
  // frames; only a slot held exclusively by this pool can be rewritten.
  std::array<std::shared_ptr<Frame>, frame_pool_size> frame_pool_;
  std::shared_ptr<const Frame> ready_;
  std::condition_variable output_wake_;
  bool output_notified_ = false;
  size_t frame_cursor_ = 0;
  std::atomic<bool> running_{false};
  std::thread thread_;
  std::condition_variable wake_;
  std::condition_variable started_wake_;
  std::mutex wake_mutex_;
  bool started_ = false;
  bool sync_wall_on_start_ = false;
  std::exception_ptr startup_error_;
  xgc2::chassis_hold::ChassisHold hold_; // destroyed before the sink, feedback and wake state
  Slot *find_slot(uint64_t id);
  const Slot *find_slot(uint64_t id) const;
  State state(uint64_t, const Slot &) const;
  Result apply(Command &);
  Result apply_control(const ControlSample &, Slot &);
  void apply_controls();
  void zero_command(const Entity &, size_t dense);
  bool write_zero(const std::string &, std::string &) override; // HOLD tick, world thread only
  bool latest(const std::string &, xgc2::chassis_hold::Feedback &) override;
  void reset(Slot &, Model &&);
  void reserve_frames(); // topology changes; frame state capacity growth
  void emit();
  void finish(const Ticket &, Result);
  void cancel_pending_controls(Key);
  void run();
};
} // namespace xsim
