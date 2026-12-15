#include "world.hpp"
#include <cmath>
#include <cstring>
#include <limits>
#include <pthread.h>
namespace xsim {
namespace {
bool continuous(Op op) {
  return op == Op::Pva || op == Op::Attitude || op == Op::Velocity;
}
xgc2::chassis_hold::HoldOptions hold_options(std::string instance, World &world,
                                           xgc2::chassis_hold::FeedbackSource &feedback) {
  xgc2::chassis_hold::HoldOptions options;
  options.domain.instance_id = std::move(instance);
  options.domain.wake = [&world] { world.wake(); };
  options.feedback = &feedback;
  return options;
}
} // namespace
World::World(int64_t e, int64_t d, int64_t o, unsigned c, int64_t maximum,
             std::string instance, bool sync_wall_on_start)
    : epoch(e), dt(d), output_period(o), time_(e), next_output_(e), catchup_(c),
      physics_clock_(d, maximum), sync_wall_on_start_(sync_wall_on_start),
      hold_(hold_options(std::move(instance), *this, *this), *this) {
  if (e <= 0 || d <= 0 || o <= 0 || d > INT64_MAX-e || !c || e > INT64_MAX - o)
    throw std::invalid_argument(
        "explicit positive session epoch, step and output period required");
  metrics.sim_ns = e;
  metrics.scheduling_period_ns = d;
  next_output_ = epoch + output_period;
  for (auto &frame : frame_pool_) frame = std::make_shared<Frame>();
}
World::~World() { stop(); }
void World::submit(const Ticket &t) {
  t->queued_at = Clock::now();
  // Arrival is a not-before guard, not a separate world integration event.
  if (continuous(t->op) && running_ && !metrics.paused) {
    const auto wall = std::chrono::duration_cast<std::chrono::nanoseconds>(
                          Clock::now().time_since_epoch()).count();
    const auto offset = wall_offset_ns_.load();
    t->arrival_ns = offset > INT64_MAX - wall ? INT64_MAX : wall + offset;
  }
  {
    std::lock_guard<std::mutex> l(input_mutex_);
    bool replaced = false;
    if (continuous(t->op)) {
      for (auto i = inbox_.rbegin(); i != inbox_.rend(); ++i) {
        if (!continuous((*i)->op)) break;
        if ((*i)->key.id == t->key.id &&
            (*i)->key.generation == t->key.generation && (*i)->op == t->op &&
            (*i)->at == t->at) {
          (*i)->phase = 3;
          *i = t;
          ++metrics.input_misses;
          replaced = true;
          break;
        }
      }
    }
    if (!replaced) inbox_.push_back(t);
  }
  wake();
}
void World::submit_control(Entity &entity, const ControlSample &sample) {
  if (entity.controls.publish(sample)) ++metrics.input_misses;
  // The owner snapshots this counter before consuming mailboxes. Either it
  // sees this publication, or its paused wait detects the change. Publishing
  // after that wait's predicate observes paused=true and takes the wake lock.
  ++control_revision_;
  if (metrics.paused) wake();
}
void World::wake() {
  // What the caller published (an inbox entry, a HOLD state change) precedes the wake revision, which is taken
  // under the wake mutex.
  {
    std::lock_guard<std::mutex> l(wake_mutex_);
    ++wake_revision_;
  }
  wake_.notify_one();
}
bool World::wait(const Ticket &t) {
  std::unique_lock<std::mutex> l(t->mutex);
  while (t->phase.load(std::memory_order_acquire) < 2) {
    if (Clock::now() >= t->deadline) {
      int queued = 0;
      if (t->phase.compare_exchange_strong(queued, 3))
        return false;
      // Claimed work has won the race: await its actual result. World never
      // takes this caller-owned mutex. Short timed waits also cover a notify
      // between the atomic predicate read and condition-variable sleep.
    }
    t->done.wait_for(l, std::chrono::milliseconds(1));
  }
  t->feedback_at = Clock::now();
  return t->phase.load(std::memory_order_acquire) == 2;
}
World::Slot *World::find_slot(uint64_t id) {
  const auto it = slot_index_.find(id);
  return it == slot_index_.end() ? nullptr : &slots_[it->second].slot;
}
const World::Slot *World::find_slot(uint64_t id) const {
  const auto it = slot_index_.find(id);
  return it == slot_index_.end() ? nullptr : &slots_[it->second].slot;
}
void World::finish(const Ticket &t, Result r) {
  const bool capture = r.success || r.interrupted;
  if (capture && t->capture_state && !r.has_state && r.key.id) {
    if (const auto *found = find_slot(r.key.id)) {
      r.state = state(r.key.id, *found);
      r.has_state = true;
    }
  }
  if (t->capture_states) {
    t->states.clear();
    // A delayed Step can finish after membership changes. Never allocate on
    // the world thread if its caller supplied insufficient result capacity.
    if (capture && t->states.capacity() < slots_.size()) {
      r.success = false;
      r.reason = 5;
    } else if (capture) {
      for (const auto &entry : slots_)
        t->states.push_back(state(entry.id, entry.slot));
    }
  }
  if (!r.interrupted) r.applied = true;
  r.stamp = time_;
  r.step = steps_;
  r.paused = metrics.paused;
  const int terminal_phase = r.interrupted ? 4 : 2;
  t->result = std::move(r);
  t->phase.store(terminal_phase, std::memory_order_release);
  t->done.notify_all();
  t->signal();
}
void World::cancel_pending_controls(Key key) {
  if (auto *found = find_slot(key.id)) {
    found->pending_controls_count = 0;
    ControlSample discarded;
    found->entity->controls.take(discarded);
  }
  const auto cancel = [key](const Ticket &ticket) {
    if (!continuous(ticket->op) || ticket->key.id != key.id ||
        ticket->key.generation != key.generation)
      return;
    int queued = 0;
    if (ticket->phase.compare_exchange_strong(queued, 3)) {
      ticket->done.notify_all();
      ticket->signal();
    }
  };
  for (const auto &ticket : commands_) cancel(ticket);
  std::lock_guard<std::mutex> lock(input_mutex_);
  for (const auto &ticket : inbox_) cancel(ticket);
}
void World::zero_command(const Entity &e, size_t i) {
  if (e.config.kind == Kind::Scout)
    scouts_[i].model.command(scouts_[i].age, 0, 0);
  else if (e.config.kind == Kind::Mecanum)
    mecanums_[i].model.command(0, 0, 0);
}
void World::reset(Slot &s, Model &&m) {
  auto &e = *s.entity;
  const auto i = s.dense;
  if (e.config.kind == Kind::FS150) {
    flights_[i] = std::get<Flight>(std::move(m));
    flights_[i].model.bind(bodies_, i);
    flights_[i].ever_started = e.enabled;
  } else if (e.config.kind == Kind::Scout) {
    scouts_[i] = std::get<Scout>(std::move(m));
    scouts_[i].model.bind(scout_poses_, i);
  } else {
    mecanums_[i] = std::get<Mecanum>(std::move(m));
    mecanums_[i].model.bind(mecanum_poses_, i);
  }
  ++e.generation;
  e.generation_stamp = time_;
}
Result World::apply(Command &c) {
  Result r;
  r.success = true;
  if (c.capture_states) {
    c.states.clear();
    const auto required = slots_.size() + (c.op == Op::Add ? 1 : 0);
    if (c.states.capacity() < required) {
      r.success = false;
      r.reason = 5;
      return r;
    }
  }
  if (c.op == Op::Pause) {
    metrics.paused = true;
    return r;
  }
  if (c.op == Op::Resume) {
    if (stepping_) { r.success = false; r.reason = 2; return r; }
    if (!metrics.paused) return r;
    const auto wall = std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
    // Rebase both clocks at the transition, including Pause/Resume commands
    // consumed in one boundary before run() can observe the paused state.
    physics_clock_.rebase(wall, time_);
    wall_offset_ns_ = time_ - wall;
    metrics.paused = false;
    return r;
  }
  if (c.op == Op::Step) {
    r.success = metrics.paused && c.steps > 0 && stepping_ == 0 && c.steps<=uint64_t((INT64_MAX-time_)/dt);
    if (r.success) {
      c.starting_step = steps_;
      stepping_ = c.steps;
    } else
      r.reason = 2;
    return r;
  }
  if (c.op == Op::Add) {
    auto &p = *c.prepared;
    auto e = p.entity;
    for (const auto &s : slots_)
      if (s.slot.entity->config.name == e->config.name) {
        r.success = false;
        r.reason = 4;
        return r;
      }
    // Scout and Mecanum entities are the HOLD roster. An ID of a removed entity gets its HOLD state back.
    const bool chassis = e->config.kind != Kind::FS150;
    if (chassis && !hold_.add(e->public_id)) {
      r.success = false;
      r.reason = 4;
      return r;
    }
    e->id = next_id_++;
    e->generation_stamp = time_;
    size_t i;
    if (e->config.kind == Kind::FS150) {
      i = flights_.size();
      bodies_.append(std::get<Flight>(p.model).model.body_state());
      flights_.push_back(std::get<Flight>(std::move(p.model)));
      flights_.back().model.bind(bodies_, i);
      flight_ids_.push_back(e->id);
      flight_enabled_.push_back(0);
    } else if (e->config.kind == Kind::Scout) {
      i = scouts_.size();
      scout_poses_.append(std::get<Scout>(p.model).model.pose());
      scouts_.push_back(std::get<Scout>(std::move(p.model)));
      scouts_.back().model.bind(scout_poses_, i);
      scout_ids_.push_back(e->id);
    } else {
      i = mecanums_.size();
      mecanum_poses_.append(std::get<Mecanum>(p.model).model.pose());
      mecanums_.push_back(std::get<Mecanum>(std::move(p.model)));
      mecanums_.back().model.bind(mecanum_poses_, i);
      mecanum_ids_.push_back(e->id);
    }
    slot_index_[e->id] = slots_.size();
    slots_.push_back({e->id, Slot{e, i}});
    if (chassis)
      hold_ids_.emplace(e->public_id, e->id);
    e->alive = true;
    reserve_frames();
    r.key = {e->id, e->generation};
    return r;
  }
  if (c.op == Op::Reset && !c.key.id) {
    if (c.action == 0 && c.resets.size() != slots_.size()) {
      r.success = false;
      r.reason = 1;
      return r;
    }
    for (auto &v : c.resets) {
      auto *s = find_slot(v.first.id);
      if (!s || s->entity->generation != v.first.generation) {
        r.success = false;
        r.reason = 1;
        return r;
      }
    }
    for (auto &v : c.resets)
      reset(*find_slot(v.first.id), std::move(v.second));
    return r;
  }
  const auto slot_it = slot_index_.find(c.key.id);
  if (slot_it == slot_index_.end()) {
    r.success = false;
    r.reason = 1;
    return r;
  }
  const size_t slot_pos = slot_it->second;
  auto &s = slots_[slot_pos].slot;
  auto &e = *s.entity;
  auto i = s.dense;
  r.key = {e.id, e.generation};
  r.enabled = e.enabled;
  const bool observe = c.op == Op::Provider && c.action == 0;
  const bool repeated_start = c.op == Op::Provider && c.action == 1 &&
                              e.enabled && e.generation > 0 &&
                              c.key.generation == e.generation - 1;
  if (!observe && !repeated_start && c.key.generation != e.generation) {
    r.success = false;
    r.reason = 1;
    return r;
  }
  if (c.op == Op::Remove) {
    c.retired = s.entity;
    e.alive = false;
    e.enabled = false;
    if (c.capture_state) {
      r.state = state(e.id, s);
      r.has_state = true;
    }
    auto erase = [&](auto &models, auto &ids, auto &columns) {
      if (i + 1 != models.size()) {
        models[i] = std::move(models.back());
        ids[i] = ids.back();
        find_slot(ids[i])->dense = i;
        models[i].model.rebind(i);
      }
      columns.erase(i);
      models.pop_back();
      ids.pop_back();
    };
    if (e.config.kind == Kind::FS150) {
      flight_enabled_[i] = flight_enabled_.back();
      flight_enabled_.pop_back();
      erase(flights_, flight_ids_, bodies_);
    }
    else if (e.config.kind == Kind::Scout)
      erase(scouts_, scout_ids_, scout_poses_);
    else
      erase(mecanums_, mecanum_ids_, mecanum_poses_);
    if (e.config.kind != Kind::FS150) {
      hold_ids_.erase(e.public_id);
      hold_.remove(e.public_id); // the HOLD state of the ID stays for a re-created entity
    }
    slot_index_.erase(slot_it);
    if (slot_pos + 1 != slots_.size()) {
      slots_[slot_pos] = std::move(slots_.back());
      slot_index_[slots_[slot_pos].id] = slot_pos;
    }
    slots_.pop_back();
    r.enabled = false;
    return r;
  }
  if (c.op == Op::Reset) {
    reset(s, std::move(c.prepared->model));
    r.key.generation = e.generation;
    return r;
  }
  if (c.op == Op::SetEnabled) {
    if (!c.enabled) {
      cancel_pending_controls({e.id, e.generation});
      zero_command(e, i);
    }
    e.enabled = c.enabled;
    if (e.config.kind == Kind::FS150) {
      flight_enabled_[i] = c.enabled;
      if (c.enabled) flights_[i].ever_started = true;
    }
    // Unlike the legacy Provider start, this does not reconstruct a model,
    // change its generation, or reset its physical/controller state.
    r.enabled = c.enabled;
    return r;
  }
  if (c.op == Op::Provider) {
    if (c.action == 1 && !e.enabled) {
      reset(s, std::move(c.prepared->model));
      e.enabled = true;
      if (e.config.kind == Kind::FS150)
        flights_[i].ever_started = true;
    } else if (c.action == 2) {
      e.enabled = false;
      zero_command(e, i);
    } else if (c.action < 0 || c.action > 2) {
      r.success = false;
      r.reason = 2;
    }
    if (e.config.kind == Kind::FS150)
      flight_enabled_[i] = e.enabled;
    r.key.generation = e.generation;
    r.enabled = e.enabled;
    return r;
  }
  if (continuous(c.op)) return apply_control(c, s);
  if (!e.enabled) {
    r.success = false;
    r.reason = 2;
    return r;
  }
  if (e.config.kind != Kind::FS150) {
    r.success = false;
    r.reason = 3;
    return r;
  }
  auto &f = flights_[i];
  if (c.op == Op::Arm && (c.action < 0 || c.action > 1)) {
    r.success = false;
    r.reason = 3;
    return r;
  }
  if (c.op == Op::Arm)
    r.success = f.model.request_arm(c.arm, c.action == 1);
  else if (c.op == Op::Reboot) {
    r.success = f.model.request_reboot();
    if (r.success) {
      cancel_pending_controls({e.id, e.generation});
      f.set_mode("POSCTL");
    }
  }
  else if (c.op == Op::Mode) {
    FlightMode mode;
    if (c.mode == "OFFBOARD")
      mode = FlightMode::Offboard;
    else if (c.mode == "POSCTL" || c.mode == "ALTCTL" ||
             c.mode == "AUTO.LOITER")
      mode = FlightMode::Hold;
    else if (c.mode == "AUTO.LAND")
      mode = FlightMode::Land;
    else {
      r.success = false;
      r.reason = 3;
      return r;
    }
    r.success = f.model.request_mode(mode);
    if (r.success)
      f.set_mode(c.mode);
  } else {
    r.success = false;
    r.reason = 3;
  }
  if (!r.success && !r.reason)
    r.reason = 2;
  return r;
}
Result World::apply_control(const ControlSample &c, Slot &s) {
  Result r;
  auto &e = *s.entity;
  const auto i = s.dense;
  r.key = {e.id, e.generation};
  r.enabled = e.enabled;
  if (c.key.id != e.id || c.key.generation != e.generation || !e.alive) {
    r.reason = 1;
    return r;
  }
  if (!e.enabled) {
    r.reason = 2;
    return r;
  }
  if (c.op == Op::Velocity && e.config.kind != Kind::FS150) {
    if (!c.velocity.allFinite()) {
      r.reason = 2;
      return r;
    }
    if (!hold_.admit(e.public_id, c.received_ns)) {
      ++metrics.hold_refused;
      r.reason = 6;
      return r;
    }
    if (e.config.kind == Kind::Scout)
      scouts_[i].model.command(scouts_[i].age, c.velocity.x(), c.velocity.z());
    else
      mecanums_[i].model.command(c.velocity.x(), c.velocity.y(), c.velocity.z());
    r.success = true;
    return r;
  }
  if (e.config.kind != Kind::FS150) {
    r.reason = 3;
    return r;
  }
  auto &f = flights_[i];
  if (c.op == Op::Pva) {
    // ROS local position coordinates differ by the declared origin translation.
    auto p = c.pva;
    if (p.coordinate_frame == 1)
      for (int axis = 0; axis < 3; ++axis)
        p.position[axis] += e.config.local_origin[axis];
    r.success = f.model.setpoint(
        decodePositionTarget(p, f.model.orientation(), f.model.yaw()));
  } else if (c.op == Op::Attitude)
    r.success = f.model.attitude_setpoint(c.attitude);
  else {
    r.success = false;
    r.reason = 3;
  }
  if (!r.success && !r.reason)
    r.reason = 2;
  return r;
}
void World::apply_controls() {
  const uint64_t rev = control_revision_.load(std::memory_order_acquire);
  if (rev == consumed_control_revision_ && deferred_control_count_ == 0)
    return;
  const auto now = Clock::now();
  size_t remaining_deferred = 0;
  ControlSample incoming;
  for (auto &entry : slots_) {
    auto &slot = entry.slot;
    auto &entity = *slot.entity;
    const bool received = entity.controls.take(incoming);
    if (!received && slot.pending_controls_count == 0) continue;

    // Read old deferred values before the latest publication. A newer due sample
    // supersedes all earlier ones. A future sample must not hide the next due
    // sample; intermediate later predictions can still be coalesced.
    const ControlSample *due = nullptr, *next = nullptr, *latest = nullptr;
    size_t valid = 0;
    const auto consider = [&](const ControlSample &sample) {
      if (now >= sample.deadline || !entity.enabled ||
          sample.key.generation != entity.generation) return;
      ++valid;
      if (sample.at <= time_) {
        due = &sample;
        next = latest = nullptr;
      } else if (!next || sample.at <= next->at) {
        next = &sample;
        latest = nullptr;
      } else {
        latest = &sample;
      }
    };
    for (size_t i = 0; i < slot.pending_controls_count; ++i)
      consider(slot.pending_controls[i]);
    if (received) consider(incoming);

    if (due) {
      try {
        if (apply_control(*due, slot).success) ++revision_;
      } catch (const std::exception &) {
        // Keep the same numeric exception boundary as reliable requests.
        ++metrics.input_misses;
      }
    }
    // Retained pointers follow source order, so forward compaction cannot
    // overwrite the successor before it is copied.
    slot.pending_controls_count = 0;
    if (next) {
      if (next != &slot.pending_controls[0]) slot.pending_controls[0] = *next;
      ++slot.pending_controls_count;
      ++remaining_deferred;
    }
    if (latest) {
      if (latest != &slot.pending_controls[1]) slot.pending_controls[1] = *latest;
      ++slot.pending_controls_count;
    }
    const size_t superseded = valid - slot.pending_controls_count - (due ? 1 : 0);
    if (superseded) metrics.input_misses += superseded;
  }
  consumed_control_revision_ = rev;
  deferred_control_count_ = remaining_deferred;
}
void World::apply_commands() {
  const auto now = Clock::now();
  {
    std::unique_lock<std::mutex> l(input_mutex_, std::try_to_lock);
    if (l.owns_lock())
      commands_.splice(commands_.end(), inbox_);
  }
  for (auto i = commands_.begin(); i != commands_.end();) {
    auto t = *i;
    if (std::max(t->at, t->arrival_ns) > time_ && continuous(t->op) && now < t->deadline &&
        t->phase == 0) {
      ++i;
      continue;
    }
    i = commands_.erase(i);
    int expected = 0;
    if (Clock::now() >= t->deadline) {
      t->phase.compare_exchange_strong(expected, 3);
      t->done.notify_all();
  t->signal();
      continue;
    }
    if (!t->phase.compare_exchange_strong(expected, 1))
      continue;
    t->applied_at = Clock::now();
    Result r;
    try {
      r = apply(*t);
    } catch (const std::exception &) {
      r.success = false;
      r.reason = 5;
    }
    if (r.success)
      ++revision_;
    if (t->op == Op::Step && r.success)
      step_waiters_.push_back(t);
    else
      finish(t, r);
  }
}
void World::boundary() {
  apply_commands();
  apply_controls();
  // Only the world thread ticks after startup; deterministic fixtures use one owner thread throughout.
  // The facade polls the twists recorded by the zero sink after the domain has written every held robot.
  hold_samples_.clear();
  hold_.tick();
}
bool World::write_zero(const std::string &public_id, std::string &error) {
  const auto roster = hold_ids_.find(public_id);
  if (roster == hold_ids_.end()) {
    error = "entity is not in the world";
    return false;
  }
  const auto *found = find_slot(roster->second);
  if (!found) {
    error = "entity is not in the world";
    return false;
  }
  const auto &slot = *found;
  const auto &e = *slot.entity;
  // Zero replaces the model's command and drops the velocity commands still waiting for their time.
  cancel_pending_controls({e.id, e.generation});
  zero_command(e, slot.dense);
  if (e.config.kind == Kind::Scout) {
    const auto twist = scouts_[slot.dense].model.velocity();
    hold_samples_.push_back({e.id, std::abs(twist.linear_m_s), std::abs(twist.yaw_rad_s)});
  } else {
    const auto &m = mecanums_[slot.dense].model;
    hold_samples_.push_back({e.id, m.body_velocity().norm(), std::abs(m.yaw_rate())});
  }
  return true;
}
bool World::latest(const std::string &public_id, xgc2::chassis_hold::Feedback &feedback) {
  const auto roster = hold_ids_.find(public_id);
  if (roster == hold_ids_.end()) return false;
  for (const auto &sample : hold_samples_)
    if (sample.id == roster->second) {
      feedback = {sample.linear, sample.angular, hold_.now()};
      return true;
    }
  return false;
}
void World::advance() { advance(dt); }
void World::advance(int64_t elapsed_ns) {
  if (elapsed_ns < PhysicsClock::minimum_step || elapsed_ns > 20000000)
    throw std::invalid_argument("integration duration must be 1 us..20 ms");
  const auto begin = Clock::now();
  if (elapsed_ns > INT64_MAX - time_) { metrics.paused = true; return; }
  const double h = double(elapsed_ns) * 1e-9;
  for (size_t i = 0; i < flights_.size(); ++i) {
    auto &f = flights_[i];
    step_robot(f, flight_enabled_[i], h);
  }
  for (auto &s : scouts_)
    step_robot(s, elapsed_ns);
  for (auto &m : mecanums_)
    step_robot(m, h);
  ++steps_;
  time_ += elapsed_ns;
  metrics.last_dt_ns = elapsed_ns;
  metrics.steps = steps_;
  metrics.sim_ns = time_;
  if (time_ >= next_output_) {
    emit();
    const auto next_index=(time_-epoch)/output_period+1;
    next_output_=next_index>(INT64_MAX-epoch)/output_period?INT64_MAX:epoch+next_index*output_period;
  }
  if (stepping_ && --stepping_ == 0) {
    for (auto &t : step_waiters_) {
      Result r;
      r.success = true;
      r.completed_steps = steps_ - t->starting_step;
      finish(t, r);
    }
    step_waiters_.clear();
    emit();
  }
  const auto elapsed =
      std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - begin)
          .count();
  metrics.step_latency_ns = elapsed;
  if (elapsed > metrics.max_step_latency_ns)
    metrics.max_step_latency_ns = elapsed;
}
State World::state(uint64_t id, const Slot &s) const {
  State v;
  v.entity = s.entity;
  auto &e = *s.entity;
  v.key = {id, e.generation};
  v.stamp = time_;
  v.enabled = e.enabled;
  v.body_returns = e.config.body_returns;
  const auto i = s.dense;
  if (e.config.kind == Kind::FS150) {
    const auto &f = flights_[i];
    const auto ts = f.model.state();
    v.position = ts.position;
    v.velocity = ts.velocity;
    v.orientation = f.model.orientation();
    v.omega = f.model.angular_velocity_body();
    v.specific_force = f.model.specific_force_body();
    v.armed = f.model.armed();
    v.landed = f.model.landed();
    v.control = f.model.control_output();
    v.rotors = f.model.rotor_speed();
    v.mode = f.mode;
  } else {
    auto pose = e.config.kind == Kind::Scout ? scouts_[i].model.pose()
                                             : mecanums_[i].model.pose();
    Eigen::Vector2d body;
    if (e.config.kind == Kind::Scout) {
      auto u = scouts_[i].model.velocity();
      body = {u.linear_m_s, 0};
      v.omega.z() = u.yaw_rad_s;
      v.specific_force = scouts_[i].model.specific_force_body();
    } else {
      body = mecanums_[i].model.body_velocity();
      v.omega.z() = mecanums_[i].model.yaw_rate();
      v.specific_force = mecanums_[i].model.specific_force_body();
    }
    v.position = {pose.position.x(), pose.position.y(), e.config.initial.z()};
    v.orientation = Eigen::AngleAxisd(pose.yaw, Eigen::Vector3d::UnitZ());
    v.velocity.head<2>() = xgc2_math::rotationMatrix2(pose.yaw) * body;
  }
  return v;
}
Frame World::capture() const {
  Frame f;
  f.states.reserve(slots_.size());
  f.stamp = time_;
  f.steps = steps_;
  f.revision = revision_;
  for (const auto &s : slots_)
    f.states.push_back(state(s.id, s.slot));
  return f;
}
void World::reserve_frames() {
  const size_t required = slots_.size();
  for (auto &frame : frame_pool_)
    if (frame.unique() && frame->states.capacity() < required) {
      // libstdc++ unique() reads its reference count relaxed. Pair the observed
      // final consumer release with an acquire before mutating reusable storage.
      std::atomic_thread_fence(std::memory_order_acquire);
      frame->states.reserve(std::max(required, frame->states.capacity() * 2));
      ++metrics.frame_array_grows;
    }
}
void World::emit() {
  if (emitted_stamp_ == time_ && emitted_revision_ == revision_)
    return;
  Frame *frame = nullptr;
  size_t index = 0;
  for (size_t offset = 0; offset < frame_pool_size; ++offset) {
    index = (frame_cursor_ + offset) % frame_pool_size;
    if (frame_pool_[index].unique()) {
      std::atomic_thread_fence(std::memory_order_acquire);
      frame = frame_pool_[index].get();
      break;
    }
  }
  if (!frame) {
    ++metrics.output_misses;
    return;
  }
  // A slot retained across a topology change catches up once after release.
  // Ordinary frames only resize within previously reserved storage.
  if (frame->states.capacity() < slots_.size()) {
    frame->states.reserve(std::max(slots_.size(), frame->states.capacity() * 2));
    ++metrics.frame_array_grows;
  }
  frame->states.resize(slots_.size());
  size_t at = 0;
  for (const auto &s : slots_) frame->states[at++] = state(s.id, s.slot);
  frame->stamp = time_;
  frame->steps = steps_;
  frame->revision = revision_;
  std::unique_lock<std::mutex> l(output_mutex_, std::defer_lock);
  // A paused world may wait indefinitely after this final frame. Its short
  // pointer handoff must complete; ordinary ticks can still skip a busy reader.
  if (metrics.paused) l.lock();
  else if (!l.try_lock()) {
    ++metrics.output_misses;
    return;
  }
  if (ready_) ++metrics.output_misses;
  ready_ = frame_pool_[index];
  frame_cursor_ = (index + 1) % frame_pool_size;
  emitted_revision_ = revision_;
  emitted_stamp_ = time_;
  l.unlock();
  output_wake_.notify_one();
}
bool World::take_frame(std::shared_ptr<const Frame> &f) {
  std::lock_guard<std::mutex> l(output_mutex_);
  if (!ready_) return false;
  f = std::move(ready_);
  return true;
}
bool World::take_frame(Frame &f) {
  std::shared_ptr<const Frame> shared;
  if (!take_frame(shared)) return false;
  f = *shared;
  return true;
}
bool World::wait_frame(std::shared_ptr<const Frame> &f) {
  std::unique_lock<std::mutex> l(output_mutex_);
  output_wake_.wait(l, [this] { return ready_ || output_notified_; });
  output_notified_ = false;
  f = std::move(ready_);
  return bool(f);
}
void World::wake_output() {
  {
    std::lock_guard<std::mutex> l(output_mutex_);
    output_notified_ = true;
  }
  output_wake_.notify_one();
}
void World::start() {
  std::unique_lock<std::mutex> lock(wake_mutex_);
  if (!running_) {
    if (started_ || startup_error_ || thread_.joinable())
      throw std::logic_error("a stopped World cannot be restarted; construct a new World");
    started_ = false;
    startup_error_ = nullptr;
    running_ = true;
    try {
      thread_ = std::thread([this] { run(); });
    } catch (...) {
      running_ = false;
      throw;
    }
  }
  started_wake_.wait(lock, [this] { return started_ || startup_error_ || !running_; });
  if (startup_error_) std::rethrow_exception(startup_error_);
  if (!started_) throw std::runtime_error("world stopped before native startup completed");
}
void World::stop() {
  {
    std::lock_guard<std::mutex> l(wake_mutex_);
    running_ = false;
  }
  wake_.notify_all();
  started_wake_.notify_all();
  if (thread_.joinable())
    thread_.join();
  std::lock_guard<std::mutex> l(input_mutex_);
  commands_.splice(commands_.end(), inbox_);
  for (auto &t : commands_) {
    t->phase = 3;
    t->done.notify_all();
  t->signal();
  }
  commands_.clear();
  for (auto &t : step_waiters_) {
    Result result;
    result.interrupted = true;
    result.completed_steps = steps_ - t->starting_step;
    result.applied = result.completed_steps != 0;
    finish(t, std::move(result));
  }
  step_waiters_.clear();
  stepping_ = 0;
}
void World::run() {
  pthread_setname_np(pthread_self(), "xsim-world");
  const auto nanoseconds = [](Clock::time_point p) {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(p.time_since_epoch()).count();
  };
  auto wall = nanoseconds(Clock::now());
  bool was_paused = metrics.paused;
  bool catching_up = false;
  try {
    if (sync_wall_on_start_ && !metrics.paused) {
      const auto utc_now = std::chrono::duration_cast<std::chrono::nanoseconds>(
                               std::chrono::system_clock::now().time_since_epoch()).count();
      if (utc_now > time_) {
        time_ = utc_now;
        metrics.sim_ns = time_;
        const auto next_index = (time_ - epoch) / output_period + 1;
        next_output_ = next_index > (INT64_MAX - epoch) / output_period
                           ? INT64_MAX
                           : epoch + next_index * output_period;
      }
    }
    physics_clock_.rebase(wall, time_);
    wall_offset_ns_ = time_ - wall;
    boundary();
    // The first HOLD tick runs on this world thread before start returns. A saturated output
    // pool must not be reported as initialized merely because its thread exists.
    emitted_stamp_ = -1;
    emitted_revision_ = UINT64_MAX;
    emit();
    if (emitted_stamp_ != time_ || emitted_revision_ != revision_)
      throw std::runtime_error("initial world snapshot could not be published");
  } catch (...) {
    {
      std::lock_guard<std::mutex> lock(wake_mutex_);
      startup_error_ = std::current_exception();
      running_ = false;
    }
    started_wake_.notify_all();
    return;
  }
  {
    std::lock_guard<std::mutex> lock(wake_mutex_);
    started_ = true;
  }
  started_wake_.notify_all();
  while (running_) {
    // Capture the wake revision before draining the inbox.
    const auto control_revision = control_revision_.load();
    const auto wake_revision = wake_revision_.load();
    const auto boundary_begin = nanoseconds(Clock::now());
    boundary();
    const auto begin = nanoseconds(Clock::now());
    if (!metrics.paused) {
      // Charge command/HOLD work even when an early management wake does not
      // integrate. Resume may have rebased inside this boundary: do not charge
      // work before its new active-wall anchor, or any condition-variable wait.
      const auto active_begin = std::max(boundary_begin, time_ - wall_offset_ns_.load());
      physics_clock_.observe(0, begin - active_begin);
    }
    if (metrics.paused) {
      metrics.lag_ns = 0;
      if (!was_paused) metrics.active_wall_ns += begin - wall;
      was_paused = true;
      catching_up = false;
      unsigned batch = 0;
      while (running_ && stepping_ && batch++ < catchup_) {
        advance();
        boundary();
      }
      emit();
      std::unique_lock<std::mutex> l(wake_mutex_);
      const auto changed = [&] {
        return !running_ || wake_revision_ != wake_revision ||
               control_revision_ != control_revision;
      };
      if (stepping_) wake_.wait_for(l, std::chrono::microseconds(100), changed);
      else wake_.wait(l, changed);
      continue;
    }
    if (was_paused) {
      // Resume already set the shared anchor. Include any work after that
      // command in this boundary in the active-wall denominator as well.
      wall = time_ - wall_offset_ns_.load();
      was_paused = false;
    }
    if (!catching_up && begin < physics_clock_.next_wake()) {
      std::unique_lock<std::mutex> l(wake_mutex_);
      wake_.wait_until(l, Clock::time_point(std::chrono::nanoseconds(physics_clock_.next_wake())),
                      [&] { return !running_ || wake_revision_ != wake_revision; });
      continue;
    }
    const auto before = time_;
    unsigned batch = 0;
    while (running_ && !metrics.paused && batch++ < catchup_) {
      // A boundary can pause and resume within this batch. Re-read the clock
      // mapping so its old catch-up target cannot outlive the resume rebase.
      auto h = physics_clock_.step(physics_clock_.target(begin), time_);
      if (!h) break;
      advance(h);
      boundary();
      if (nanoseconds(Clock::now()) - begin >= 4000000) break;
    }
    const auto end = nanoseconds(Clock::now());
    const auto integrated = time_ - before;
    physics_clock_.observe(integrated, integrated ? end - begin : 0);
    physics_clock_.schedule(end);
    metrics.realtime_ns += integrated;
    metrics.active_wall_ns += end - wall;
    wall = end;
    metrics.scheduling_period_ns = physics_clock_.period();
    metrics.clock_degradations = physics_clock_.degradations();
    metrics.lag_ns = std::max<int64_t>(0, physics_clock_.target(end) - time_);
    std::unique_lock<std::mutex> l(wake_mutex_);
    const auto changed = [&] { return !running_ || wake_revision_ != wake_revision; };
    catching_up = physics_clock_.target(begin) - time_ >= PhysicsClock::minimum_step;
    if (catching_up) {
      // Catch-up batches wait 100 us, interruptible by stop.
      wake_.wait_for(l, std::chrono::microseconds(100), [&] { return !running_; });
    } else {
      wake_.wait_until(l, Clock::time_point(std::chrono::nanoseconds(physics_clock_.next_wake())), changed);
    }
  }
}
} // namespace xsim
