#include "whale/core/Subsystem.h"

#include "whale/core/Log.h"

#include <algorithm>
#include <random>
#include <set>

namespace whale {

bool SubsystemCollection::add(std::unique_ptr<Subsystem> subsystem) {
    if (subsystem == nullptr || started_) {
        return false;
    }
    if (find(subsystem->name()) != nullptr) {
        WHALE_LOG_WARN("subsystem", "refusing duplicate service '{}'", subsystem->name());
        return false;
    }
    if (!subsystem->should_create()) {
        WHALE_LOG_INFO("subsystem", "service '{}' declined to be created in this run", subsystem->name());
        return false;
    }
    Entry entry;
    entry.instance = std::move(subsystem);
    entry.instance->created_ = true;
    entries_.push_back(std::move(entry));
    return true;
}

u32 SubsystemCollection::initialize_all() {
    started_ = true;
    u32 started_count = 0;
    // Repeated passes so a service can name a dependency registered later in the list; a pass that starts
    // nothing ends the loop, which also bounds it when a dependency cycle exists.
    bool progressed = true;
    while (progressed) {
        progressed = false;
        for (Entry& entry : entries_) {
            // A service dropped by an earlier pass has no instance left; iterating into it would be a
            // null dereference on the very path this collection exists to make safe.
            if (entry.initialized || entry.instance == nullptr) {
                continue;
            }
            Subsystem& subsystem = *entry.instance;
            if (!dependencies_ready(subsystem)) {
                continue;
            }
            if (!subsystem.initialize()) {
                WHALE_LOG_ERROR("subsystem", "service '{}' failed to initialise; dropping it",
                              subsystem.name());
                // A service that failed is removed rather than kept half-alive, so no caller can find it.
                entry.initialized = false;
                failed_names_.emplace_back(subsystem.name());
                entry.instance.reset();
                progressed = true;
                continue;
            }
            entry.initialized = true;
            entry.instance->initialized_ = true;
            ++started_count;
            progressed = true;
        }
    }
    // A service whose dependency failed to start is dropped, transitively: leaving it registered would let
    // a caller find and use a service that was never initialised, which is the failure this collection is
    // supposed to make impossible.
    bool dropped = true;
    while (dropped) {
        dropped = false;
        for (Entry& entry : entries_) {
            if (entry.instance == nullptr || entry.initialized) {
                continue;
            }
            for (const std::string_view dependency : entry.instance->dependencies()) {
                const Subsystem* provider = find(dependency);
                if (provider == nullptr && has_failed_dependency(dependency)) {
                    WHALE_LOG_WARN("subsystem",
                                 "service '{}' dropped because dependency '{}' did not start",
                                 entry.instance->name(), dependency);
                    failed_names_.emplace_back(entry.instance->name());
                    entry.instance.reset();
                    dropped = true;
                    break;
                }
            }
        }
    }
    for (const Entry& entry : entries_) {
        if (!entry.initialized && entry.instance != nullptr) {
            WHALE_LOG_WARN("subsystem", "service '{}' did not start (unmet dependency)",
                         entry.instance->name());
        }
    }
    return started_count;
}

void SubsystemCollection::shutdown_all() {
    // Reverse creation order: a service may hold resources another one produced.
    for (auto it = entries_.rbegin(); it != entries_.rend(); ++it) {
        Entry& entry = *it;
        if (entry.instance == nullptr || !entry.initialized) {
            continue;
        }
        entry.instance->shutdown();
        entry.initialized = false;
        entry.instance->initialized_ = false;
        if (!started_) {
            entry.instance.reset();
        }
    }
    entries_.clear();
    started_ = false;
}

u32 SubsystemCollection::initialized_count() const {
    return static_cast<u32>(std::count_if(entries_.begin(), entries_.end(),
                                          [](const Entry& entry) { return entry.initialized; }));
}

Subsystem* SubsystemCollection::find(std::string_view name) {
    for (Entry& entry : entries_) {
        if (entry.instance != nullptr && entry.instance->name() == name) {
            return entry.instance.get();
        }
    }
    return nullptr;
}

const Subsystem* SubsystemCollection::find(std::string_view name) const {
    for (const Entry& entry : entries_) {
        if (entry.instance != nullptr && entry.instance->name() == name) {
            return entry.instance.get();
        }
    }
    return nullptr;
}

bool SubsystemCollection::has_failed_dependency(std::string_view name) const {
    // A service that was dropped (its initialise() failed, or its own dependency did) is remembered only by
    // name, because the instance is gone: that is exactly what makes the cascade detectable.
    return std::any_of(failed_names_.begin(), failed_names_.end(),
                       [name](const std::string& failed) { return failed == name; });
}

bool SubsystemCollection::dependencies_ready(const Subsystem& subsystem) const {
    for (const std::string_view dependency : subsystem.dependencies()) {
        bool satisfied = false;
        for (const Entry& entry : entries_) {
            if (entry.instance == nullptr || entry.instance->name() != dependency) {
                continue;
            }
            satisfied = entry.initialized;
            break;
        }
        if (!satisfied) {
            return false;
        }
    }
    return true;
}

} // namespace whale

// ==== Attrval.cpp (merged into Subsystem) ====

// Header-only templates; this translation unit exists so the library
// has a source file like its siblings and so the header is compiled
// standalone in TU isolation.

// ==== Crew.cpp (merged into Subsystem) ====


namespace whale::crew {

Crew::Crew(usize worker_count) {
    usize count = worker_count;
    if (count == 0) {
        const unsigned hardware = std::thread::hardware_concurrency();
        count = hardware == 0 ? 1 : std::clamp<usize>(hardware, 1, 8);
    }
    workers_.reserve(count);
    for (usize i = 0; i < count; ++i) {
        workers_.emplace_back([this] { worker_loop(); });
    }
}

Crew::~Crew() { shutdown(); }

void Crew::worker_loop() {
    while (true) {
        std::unique_ptr<TaskBase> task;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            work_available_.wait(lock, [this] { return stopping_ || !queue_.empty(); });
            if (queue_.empty()) {
                return; // Stopping with nothing left (drained or dropped).
            }
            if (drop_queued_) {
                queue_.pop();
                continue;
            }
            task = std::move(queue_.front());
            queue_.pop();
            ++active_;
        }
        task->run();
        {
            std::lock_guard<std::mutex> lock(mutex_);
            --active_;
        }
        idle_changed_.notify_all();
    }
}

void Crew::wait_idle() {
    std::unique_lock<std::mutex> lock(mutex_);
    idle_changed_.wait(lock, [this] { return queue_.empty() && active_ == 0; });
}

void Crew::shutdown() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!workers_.empty()) {
            stopping_ = true;
        }
    }
    work_available_.notify_all();
    for (std::thread& worker : workers_) {
        if (worker.joinable()) {
            worker.join();
        }
    }
    workers_.clear();
}

void Crew::shutdown_now() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stopping_ = true;
        drop_queued_ = true;
        while (!queue_.empty()) {
            queue_.pop();
        }
    }
    work_available_.notify_all();
    idle_changed_.notify_all();
    for (std::thread& worker : workers_) {
        if (worker.joinable()) {
            worker.join();
        }
    }
    workers_.clear();
}

} // namespace whale::crew

// ==== Order.cpp (merged into Subsystem) ====


namespace whale::order {

bool Dag::add_edge(NodeId from, NodeId to) {
    if (from >= node_count_ || to >= node_count_) {
        return false;
    }
    edges_.emplace_back(from, to);
    return true;
}

std::optional<std::vector<Dag::NodeId>> Dag::sorted() const {
    const usize count = node_count_;
    std::vector<usize> indegree(count, 0);
    std::vector<std::vector<NodeId>> outgoing(count);
    for (const auto& [from, to] : edges_) {
        outgoing[from].push_back(to);
        indegree[to] += 1;
    }
    // Ready set ordered by node id: smallest first, every round.
    std::set<NodeId> ready;
    for (usize i = 0; i < count; ++i) {
        if (indegree[i] == 0) {
            ready.insert(static_cast<NodeId>(i));
        }
    }
    std::vector<NodeId> result;
    result.reserve(count);
    while (!ready.empty()) {
        const NodeId next = *ready.begin();
        ready.erase(ready.begin());
        result.push_back(next);
        for (const NodeId dependent : outgoing[next]) {
            if (--indegree[dependent] == 0) {
                ready.insert(dependent);
            }
        }
    }
    if (result.size() != count) {
        return std::nullopt;
    }
    return result;
}

} // namespace whale::order

// ==== Route.cpp (merged into Subsystem) ====


namespace whale::route {

bool Graph::add_edge(NodeId from, NodeId to, f64 weight) {
    if (from >= node_count_ || to >= node_count_ || !std::isfinite(weight) || weight < 0.0) {
        return false;
    }
    edges_.emplace_back(std::pair<NodeId, NodeId>{from, to}, weight);
    return true;
}

std::optional<Graph::Result> Graph::shortest_path(NodeId from, NodeId to) const {
    if (from >= node_count_ || to >= node_count_) {
        return std::nullopt;
    }
    if (from == to) {
        return Result{0.0, {from}};
    }

    std::vector<std::vector<std::pair<NodeId, f64>>> outgoing(node_count_);
    for (const auto& [ends, weight] : edges_) {
        outgoing[ends.first].push_back({ends.second, weight});
    }

    const f64 infinity = std::numeric_limits<f64>::infinity();
    std::vector<f64> distance(node_count_, infinity);
    std::vector<NodeId> previous(node_count_, node_count_ != 0 ? static_cast<NodeId>(node_count_) : 0);
    std::set<std::pair<f64, NodeId>> frontier;
    distance[from] = 0.0;
    frontier.insert({0.0, from});

    while (!frontier.empty()) {
        const auto [dist, node] = *frontier.begin();
        frontier.erase(frontier.begin());
        if (dist > distance[node]) {
            continue; // stale entry superseded by a shorter one
        }
        if (node == to) {
            break;
        }
        for (const auto& [neighbor, weight] : outgoing[node]) {
            const f64 candidate = dist + weight;
            if (candidate < distance[neighbor]) {
                distance[neighbor] = candidate;
                previous[neighbor] = node;
                frontier.insert({candidate, neighbor});
            }
        }
    }

    if (!std::isfinite(distance[to])) {
        return std::nullopt;
    }
    Result result;
    result.distance = distance[to];
    for (NodeId cursor = to;;) {
        result.path.push_back(cursor);
        if (cursor == from) {
            break;
        }
        cursor = previous[cursor];
    }
    std::reverse(result.path.begin(), result.path.end());
    return result;
}

} // namespace whale::route

// ==== Track.cpp (merged into Subsystem) ====


namespace whale::track {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 saturate(f32 value) { return std::clamp(finite_or_zero(value), 0.0f, 1.0f); }

struct Prepared {
    std::vector<Point> points;
};

Prepared prepare(std::span<const Point> points) {
    Prepared prepared;
    for (const Point& point : points) {
        prepared.points.push_back(Point{finite_or_zero(point.x), finite_or_zero(point.y)});
    }
    std::sort(prepared.points.begin(), prepared.points.end(),
              [](const Point& lhs, const Point& rhs) { return lhs.x < rhs.x; });
    // Duplicate x collapses to the last point at that x.
    std::vector<Point> deduped;
    for (const Point& point : prepared.points) {
        if (!deduped.empty() && deduped.back().x == point.x) {
            deduped.back() = point;
        } else {
            deduped.push_back(point);
        }
    }
    prepared.points = std::move(deduped);
    return prepared;
}

f32 eval_prepared(const Prepared& prepared, f32 x) {
    const std::vector<Point>& points = prepared.points;
    if (points.empty()) {
        return x;
    }
    if (points.size() == 1 || x <= points.front().x) {
        return points.front().y;
    }
    if (x >= points.back().x) {
        return points.back().y;
    }
    // Find the segment [i, i+1] containing x.
    usize upper = 1;
    while (upper < points.size() && points[upper].x < x) {
        ++upper;
    }
    const usize i = upper - 1;
    const f32 span = points[i + 1].x - points[i].x;
    const f32 t = span > 0.0f ? (x - points[i].x) / span : 0.0f;

    // Non-uniform Catmull-Rom tangents (dy/dx at each knot from its
    // neighbours, one-sided at the ends), evaluated as a cubic Hermite
    // segment scaled by the segment's x-span. Linear point data then
    // reproduces the line exactly, including the end segments.
    const auto tangent_at = [&](std::ptrdiff_t index) {
        const auto count = static_cast<std::ptrdiff_t>(points.size());
        const std::ptrdiff_t clamped = std::clamp(index, std::ptrdiff_t{0}, count - 1);
        const std::ptrdiff_t before = std::max(clamped - 1, std::ptrdiff_t{0});
        const std::ptrdiff_t after = std::min(clamped + 1, count - 1);
        const Point& lo = points[static_cast<usize>(before)];
        const Point& hi = points[static_cast<usize>(after)];
        const f32 dx = hi.x - lo.x;
        return dx > 0.0f ? (hi.y - lo.y) / dx : 0.0f;
    };
    const f32 p1 = points[i].y;
    const f32 p2 = points[i + 1].y;
    const f32 m1 = tangent_at(static_cast<std::ptrdiff_t>(i)) * span;
    const f32 m2 = tangent_at(static_cast<std::ptrdiff_t>(i) + 1) * span;
    const f32 t2 = t * t;
    const f32 t3 = t2 * t;
    return (2.0f * t3 - 3.0f * t2 + 1.0f) * p1 + (t3 - 2.0f * t2 + t) * m1 +
           (-2.0f * t3 + 3.0f * t2) * p2 + (t3 - t2) * m2;
}

} // namespace

f32 eval_curve(std::span<const Point> points, f32 x) {
    const Prepared prepared = prepare(points);
    return eval_prepared(prepared, finite_or_zero(x));
}

void apply_curve_image(std::vector<Vec3>& image, int width, int height,
                       std::span<const Point> curve) {
    if (width <= 0 || height <= 0 ||
        image.size() != static_cast<usize>(width) * static_cast<usize>(height)) {
        return;
    }
    const Prepared prepared = prepare(curve);
    for (Vec3& pixel : image) {
        pixel = Vec3{saturate(eval_prepared(prepared, saturate(pixel.x))),
                     saturate(eval_prepared(prepared, saturate(pixel.y))),
                     saturate(eval_prepared(prepared, saturate(pixel.z)))};
    }
}

} // namespace whale::track

// ==== trellis internals (merged into Subsystem.cpp) ====

namespace whale::trellis::detail {

// with zero enabled tickable tasks
// `EnabledTasksNum`) no task can report Running on this tick, so the state is
// terminal. An unusable slot (failed enter / no instance data) keeps Failed
// dominance; a state made only of taskless/non-tickable entries succeeds. Both
// CompletionControl values collapse to this rule because neither can stay
// Running on a state that has nothing left to tick. Used only under the gate.
[[nodiscard]] inline TaskStatus completion_status_without_tickable_tasks(bool any_unusable_slot) {
    return any_unusable_slot ? TaskStatus::Failed : TaskStatus::Succeeded;
}

// Counters and the one-shot observer live in TrellisTick.cpp so the public
// header stays free of mutable globals. All three are no-ops when the gate is
// OFF, which keeps the legacy path observationally byte-identical.
void record_completion_transition_evaluated();
void record_terminal_no_task_decision();
void record_parent_scans_skipped(u32 skipped_frames);

// True when `target` is at or below `ancestor` in the state tree. Bounded by
// kMaxActiveDepth so a corrupt asset cannot recurse without bound.
[[nodiscard]] inline bool is_descendant_of(const TrellisAsset& asset, u32 ancestor,
                                           u32 target) {
    if (ancestor == target) {
        return true;
    }
    if (ancestor >= asset.states.size()) {
        return false;
    }
    Array<u32> frontier = asset.states[ancestor].children;
    u32 depth = 0;
    while (!frontier.empty() && depth < kMaxActiveDepth + 1) {
        Array<u32> next;
        for (u32 state_index : frontier) {
            if (state_index == target) {
                return true;
            }
            if (state_index < asset.states.size()) {
                for (u32 child : asset.states[state_index].children) {
                    next.push_back(child);
                }
            }
        }
        frontier = next;
        ++depth;
    }
    return false;
}

} // namespace whale::trellis::detail

// ==== TrellisInstance.cpp (merged into Subsystem) ====


namespace whale::trellis {

// ---------------------------------------------------------------------------
// Validation
// ---------------------------------------------------------------------------

bool TrellisAsset::validate() const {
    if (states.empty()) {
        return false;
    }
    for (const State& state : states) {
        if (state.children.size() > kMaxActiveDepth) {
            return false;
        }
        for (const Transition& transition : state.transitions) {
            if (transition.target_state != kCompleteSucceeded &&
                transition.target_state != kCompleteFailed &&
                transition.target_state >= states.size()) {
                return false;
            }
        }
    }
    // Children must resolve, and no state may be reachable from itself: a cycle
    // would make selection and the upward completion walk loop forever.
    for (u32 index = 0; index < states.size(); ++index) {
        for (u32 child : states[index].children) {
            if (child >= states.size()) {
                return false;
            }
            if (detail::is_descendant_of(*this, child, index)) {
                return false;
            }
        }
    }
    return true;
}

// ---------------------------------------------------------------------------
// Task slot bookkeeping
// ---------------------------------------------------------------------------

const State& TrellisInstance::state_at(u32 index) const {
    WHALE_ASSERT(index < asset_.states.size(), "state index out of range");
    return asset_.states[index];
}

u32 TrellisInstance::task_slot_for(u32 state_index, u32 task_index) const {
    // Slots are laid out in (state, task) order at construction.
    for (u32 slot = 0; slot < task_slots_.size(); ++slot) {
        if (task_slots_[slot].state_index == state_index &&
            task_slots_[slot].task_index == task_index) {
            return slot;
        }
    }
    return 0xFFFFFFFFu;
}

TrellisInstance::TrellisInstance(const TrellisAsset& asset, u32 seed)
    : asset_(asset), seed_state_(seed == 0 ? 0x9E3779B9u : seed) {
    for (u32 state_index = 0; state_index < asset_.states.size(); ++state_index) {
        const State& state = asset_.states[state_index];
        for (u32 task_index = 0; task_index < state.tasks.size(); ++task_index) {
            TaskSlot slot;
            slot.state_index = state_index;
            slot.task_index = task_index;
            slot.task = state.tasks[task_index];
            task_slots_.push_back(std::move(slot));
        }
    }
    evaluator_data_.reserve(asset_.evaluators.size());
}

// ---------------------------------------------------------------------------
// Lifecycle
// ---------------------------------------------------------------------------

void TrellisInstance::start(void* run_context) {
    if (phase_ != RunPhase::Idle) {
        WHALE_LOG_ERROR("trellis", "start refused while a tick phase is open");
        return;
    }
    if (is_running()) {
        stop(run_context);
    }
    active_.clear();
    state_status_.clear();
    forced_transitions_.clear();
    event_queue_.clear();
    delayed_.clear();
    stop_requested_ = false;
    run_status_ = TaskStatus::Running;
    last_tick_status_ = TaskStatus::Running;

    enter_evaluators(run_context);
    // Evaluators tick once at start with dt = 0 so their data exists before
    // the first selection, which may test conditions against it.
    tick_evaluators(run_context, 0.0f);

    const std::optional<Array<u32>> selected = select_path(run_context, 0);
    if (!selected.has_value() || selected->empty()) {
        WHALE_LOG_ERROR("trellis", "start failed: the tree selected no state");
        exit_evaluators(run_context);
        run_status_ = TaskStatus::Failed;
        return;
    }
    active_ = *selected;
    state_status_.resize(active_.size());
    for (u32 index = 0; index < active_.size(); ++index) {
        state_status_[index] = enter_state(run_context, active_[index]);
        // A task that finishes during enter completes its state on this tick.
        last_tick_status_ = merge_status(last_tick_status_, state_status_[index]);
    }
    // A stop requested during the start phase is deferred to the end of it.
    if (stop_requested_) {
        stop_requested_ = false;
        stop(run_context);
    }
}

void TrellisInstance::stop(void* run_context) {
    if (phase_ != RunPhase::Idle) {
        WHALE_LOG_ERROR("trellis", "stop refused while a tick phase is open; use request_stop()");
        return;
    }
    for (usize index = active_.size(); index > 0; --index) {
        exit_state(run_context, active_[index - 1]);
    }
    active_.clear();
    state_status_.clear();
    delayed_.clear();
    forced_transitions_.clear();
    exit_evaluators(run_context);
    if (run_status_ == TaskStatus::Running) {
        run_status_ = TaskStatus::Stopped;
    }
}

void TrellisInstance::request_stop() {
    // Deferred: applied in the postlude of the open phase, or at the end of
    // stop() when no phase is open.
    stop_requested_ = true;
}

void TrellisInstance::enter_evaluators(void* run_context) {
    for (const EvaluatorBase* evaluator : asset_.evaluators) {
        std::unique_ptr<NodeInstanceData> data = evaluator->make_instance_data();
        evaluator->tree_start(run_context, *data);
        evaluator_data_.push_back(std::move(data));
    }
}

void TrellisInstance::tick_evaluators(void* run_context, f32 dt) {
    for (usize index = 0; index < asset_.evaluators.size() && index < evaluator_data_.size();
         ++index) {
        asset_.evaluators[index]->tick(run_context, *evaluator_data_[index], dt);
    }
}

void TrellisInstance::exit_evaluators(void* run_context) {
    for (usize index = evaluator_data_.size(); index > 0; --index) {
        asset_.evaluators[index - 1]->tree_stop(run_context, *evaluator_data_[index - 1]);
    }
    evaluator_data_.clear();
}

TaskStatus TrellisInstance::enter_state(void* run_context, u32 state_index) {
    const State& state = state_at(state_index);
    // gate ON only): a task whose enter fails,
    // or whose make_instance_data() yields nothing, leaves no usable slot. The
    // per-tick decision can then count only genuine tickable tasks and still
    // terminate a state made entirely of non-starters. Gate OFF keeps the
    // original slot/enter sequence unchanged.
    const bool gated = completion_decision_fix_enabled();
    TaskStatus status = TaskStatus::Running;
    for (u32 task_index = 0; task_index < state.tasks.size(); ++task_index) {
        const u32 slot = task_slot_for(state_index, task_index);
        TaskSlot& slot_ref = task_slots_[slot];
        TaskStatus entered = TaskStatus::Failed;
        if (!gated) {
            slot_ref.data = state.tasks[task_index]->make_instance_data();
            entered = state.tasks[task_index]->enter(run_context, *slot_ref.data);
        } else {
            std::unique_ptr<NodeInstanceData> data = state.tasks[task_index]->make_instance_data();
            if (data) {
                slot_ref.data = std::move(data);
                entered = state.tasks[task_index]->enter(run_context, *slot_ref.data);
                if (entered == TaskStatus::Failed) {
                    // Never tick or exit a task that did not start.
                    slot_ref.data.reset();
                }
            } else {
                slot_ref.data.reset();
            }
        }
        status = merge_status(status, entered);
        if (status == TaskStatus::Failed) {
            // A failed enter stops the remaining tasks of this state.
            break;
        }
    }
    return status;
}

void TrellisInstance::exit_state(void* run_context, u32 state_index) {
    const State& state = state_at(state_index);
    // Reverse task order, and only tasks that were entered.
    for (usize task_index = state.tasks.size(); task_index > 0; --task_index) {
        const u32 slot = task_slot_for(state_index, static_cast<u32>(task_index - 1));
        TaskSlot& slot_ref = task_slots_[slot];
        if (slot_ref.data == nullptr) {
            continue;
        }
        state.tasks[task_index - 1]->exit(run_context, *slot_ref.data);
        slot_ref.data.reset();
    }
}

TaskStatus TrellisInstance::tick_state(void* run_context, u32 state_index, f32 dt) {
    const State& state = state_at(state_index);
    if (state.tasks.empty()) {
        // A state with no tasks completes as Succeeded so completion
        // transitions can fire and empty trees terminate.
        if (completion_decision_fix_enabled()) {
            detail::record_terminal_no_task_decision();
        }
        return TaskStatus::Succeeded;
    }


    // tasks that are BOTH tickable (wants_tick()) AND have a usable slot. A
    // state with none cannot report Running on any later frame; decide the
    // terminal status here so OnState* transitions fire on THIS tick instead
    // of the state being silently left Running forever. `wants_tick()` itself
    // and the tick order below are unchanged.
    if (completion_decision_fix_enabled()) {
        u32 enabled_tickable = 0;
        bool any_unusable_slot = false;
        for (u32 task_index = 0; task_index < state.tasks.size(); ++task_index) {
            const TaskBase* task = state.tasks[task_index];
            const u32 slot = task_slot_for(state_index, task_index);
            if (task == nullptr || slot == 0xFFFFFFFFu || task_slots_[slot].data == nullptr) {
                any_unusable_slot = true;
                continue;
            }
            if (task->wants_tick()) {
                ++enabled_tickable;
            }
        }
        if (enabled_tickable == 0) {
            detail::record_terminal_no_task_decision();
            return detail::completion_status_without_tickable_tasks(any_unusable_slot);
        }
    }

    bool all_terminal = state.completion == CompletionControl::All;
    TaskStatus status = TaskStatus::Running;
    for (u32 task_index = 0; task_index < state.tasks.size(); ++task_index) {
        const TaskBase* task = state.tasks[task_index];
        const u32 slot = task_slot_for(state_index, task_index);
        TaskSlot& slot_ref = task_slots_[slot];
        if (slot_ref.data == nullptr) {
            // A task that failed its enter never started; it does not block an
            // Any-completion state but does block an All state.
            all_terminal = false;
            continue;
        }
        if (!task->wants_tick()) {
            continue;
        }
        const TaskStatus task_status = task->tick(run_context, *slot_ref.data, dt);
        if (task_status == TaskStatus::Failed) {
            // A failed task stops ticking the remaining tasks of this state.
            return merge_status(status, TaskStatus::Failed);
        }
        status = merge_status(status, task_status);
        if (task_status == TaskStatus::Running) {
            all_terminal = false;
        }
    }
    if (state.completion == CompletionControl::All) {
        // All: the state stays Running until every task is terminal; a failed
        // task then dominates (merge_status already prefers Failed).
        if (!all_terminal) {
            return TaskStatus::Running;
        }
        return status == TaskStatus::Running ? TaskStatus::Succeeded : status;
    }
    // Any: the first non-Running task completes the state (merge_status already
    // prefers the terminal one).
    return status;
}

u32 TrellisInstance::next_random() {
    // splitmix32: deterministic, seedable, no library dependency.
    seed_state_ += 0x9E3779B9u;
    u32 z = seed_state_;
    z = (z ^ (z >> 16)) * 0x21F0AAADu;
    z = (z ^ (z >> 15)) * 0x735A2D97u;
    return z ^ (z >> 15);
}

} // namespace whale::trellis

// ==== TrellisTick.cpp (merged into Subsystem) ====


namespace whale::trellis {

// Process-wide diagnostics for the opt-in completion-decision fixes. Plain
// statics match the rest of Whale's opt-in gates; tests drive one instance at
// a time, so no synchronization is added.
namespace {
bool g_completion_decision_fix_enabled = false;
CompletionDecisionStats g_completion_decision_stats{};
CompletionDecisionObserver g_completion_decision_observer = nullptr;
bool g_completion_decision_observer_fired = false;
} // namespace

void set_completion_decision_fix_enabled(bool enabled) {
    g_completion_decision_fix_enabled = enabled;
}

bool completion_decision_fix_enabled() {
    return g_completion_decision_fix_enabled;
}

CompletionDecisionStats completion_decision_stats() {
    return g_completion_decision_stats;
}

void set_completion_decision_observer(CompletionDecisionObserver observer) {
    g_completion_decision_observer = observer;
}

bool completion_decision_observer_fired() {
    return g_completion_decision_observer_fired;
}

void reset_completion_decision_stats() {
    g_completion_decision_stats = CompletionDecisionStats{};
    g_completion_decision_observer = nullptr;
    g_completion_decision_observer_fired = false;
}

namespace detail {

void record_completion_transition_evaluated() {
    if (!g_completion_decision_fix_enabled) {
        return;
    }
    ++g_completion_decision_stats.completion_transitions_evaluated;
}

void record_terminal_no_task_decision() {
    if (!g_completion_decision_fix_enabled) {
        return;
    }
    ++g_completion_decision_stats.terminal_no_task_decisions;
    // One-shot: only the first decision calls out, and reset re-arms it.
    if (!g_completion_decision_observer_fired && g_completion_decision_observer != nullptr) {
        g_completion_decision_observer_fired = true;
        g_completion_decision_observer();
    }
}

void record_parent_scans_skipped(u32 skipped_frames) {
    if (!g_completion_decision_fix_enabled) {
        return;
    }
    g_completion_decision_stats.parent_scans_skipped += skipped_frames;
}

} // namespace detail

// ---------------------------------------------------------------------------
// Tick
// ---------------------------------------------------------------------------

void TrellisInstance::tick(void* run_context, f32 dt) {
    if (phase_ != RunPhase::Idle) {
        WHALE_LOG_ERROR("trellis", "tick refused while a phase is already open");
        return;
    }
    if (!is_running()) {
        // A completed or stopped tree refuses ticks.
        return;
    }
    phase_ = RunPhase::Tick;

    // 1. Advance armed transitions, then tick evaluators and state tasks
    //    root -> leaf.
    for (usize index = 0; index < delayed_.size();) {
        delayed_[index].time_left -= dt;
        if (delayed_[index].time_left <= 0.0f) {
            const u32 state_index = delayed_[index].state_index;
            const u32 transition_index = delayed_[index].transition_index;
            for (usize shift = index + 1; shift < delayed_.size(); ++shift) {
                delayed_[shift - 1] = delayed_[shift];
            }
            delayed_.pop_back();
            // Armed conditions already passed; fire without re-testing.
            apply_transition(run_context,
                             state_at(state_index).transitions[transition_index].target_state);
            if (!is_running()) {
                break;
            }
            continue;
        }
        ++index;
    }

    tick_evaluators(run_context, dt);
    state_status_.resize(active_.size());
    TaskStatus tick_status = TaskStatus::Running;
    for (u32 index = 0; index < active_.size(); ++index) {
        state_status_[index] = tick_state(run_context, active_[index], dt);
        tick_status = merge_status(tick_status, state_status_[index]);
    }
    last_tick_status_ = tick_status;

    // 2. Transitions in the fixed per-tick order: buffered forced transitions
    //    first, then tick/event/delegate triggers, and completion only when
    //    nothing else fired. A trigger-phase transition can chain (an event
    //    can arm another), so that part re-runs under the iteration budget; a
    //    completion transition is evaluated once per tick so a state that
    //    keeps failing does not fire twice in one tick.
    bool fired = trigger_transitions(run_context);
    if (!fired) {
        fired = try_completion_transitions(run_context);
    } else {
        for (u32 iteration = 1; iteration < kTransitionIterationBudget && fired && is_running();
             ++iteration) {
            fired = trigger_transitions(run_context);
        }
    }

    phase_ = RunPhase::Idle;

    // 3. Postlude: a stop requested by a node callback during this tick is
    //    applied here, never mid-phase.
    if (stop_requested_) {
        stop_requested_ = false;
        stop(run_context);
    }
}

void TrellisInstance::send_event(u32 tag) {
    event_queue_.push_back(tag);
}

void TrellisInstance::request_transition(u32 target_state) {
    // Buffered forced transitions: taken first, skipping conditions.
    if (target_state >= asset_.states.size()) {
        WHALE_LOG_ERROR("trellis", "request_transition refused: state {} does not exist",
                      static_cast<u64>(target_state));
        return;
    }
    forced_transitions_.push_back(target_state);
}

bool TrellisInstance::event_present(u32 tag) const {
    for (u32 entry : event_queue_) {
        if (entry == tag) {
            return true;
        }
    }
    return false;
}

bool TrellisInstance::consume_event(u32 tag) {
    for (usize index = 0; index < event_queue_.size(); ++index) {
        if (event_queue_[index] == tag) {
            for (usize shift = index + 1; shift < event_queue_.size(); ++shift) {
                event_queue_[shift - 1] = event_queue_[shift];
            }
            event_queue_.pop_back();
            return true;
        }
    }
    return false;
}

void TrellisInstance::finish(void* run_context, TaskStatus status) {
    for (usize index = active_.size(); index > 0; --index) {
        exit_state(run_context, active_[index - 1]);
    }
    exit_evaluators(run_context);
    run_status_ = status;
    active_.clear();
    state_status_.clear();
    delayed_.clear();
    forced_transitions_.clear();
    event_queue_.clear();
}

// ---------------------------------------------------------------------------
// Transitions
// ---------------------------------------------------------------------------

bool TrellisInstance::conditions_pass(const Transition& transition, const void* run_context) const {
    for (const ConditionBase* condition : transition.conditions) {
        if (condition == nullptr || !condition->test(run_context)) {
            return false;
        }
    }
    return true;
}

bool TrellisInstance::trigger_transitions(void* run_context) {
    // Buffered forced transitions take priority over everything else.
    if (!forced_transitions_.empty()) {
        const u32 target = forced_transitions_[0];
        for (usize shift = 1; shift < forced_transitions_.size(); ++shift) {
            forced_transitions_[shift - 1] = forced_transitions_[shift];
        }
        forced_transitions_.pop_back();
        apply_transition(run_context, target);
        return true;
    }

    // Handlers are collected bottom-up: active states leaf -> root, and within
    // each state the authored transition order. A stable sort by descending
    // priority keeps "first collected wins" for equal priority.
    struct Handler {
        u32 state_index;
        u32 transition_index;
        TransitionPriority priority;
    };
    Array<Handler> handlers;
    for (usize depth = active_.size(); depth > 0; --depth) {
        const u32 state_index = active_[depth - 1];
        const State& state = state_at(state_index);
        for (u32 transition_index = 0; transition_index < state.transitions.size();
             ++transition_index) {
            const Transition& transition = state.transitions[transition_index];
            if (!transition.enabled) {
                continue;
            }
            // Completion triggers are only consulted when nothing else fired.
            if (transition.trigger == TransitionTrigger::OnStateCompleted ||
                transition.trigger == TransitionTrigger::OnStateSucceeded ||
                transition.trigger == TransitionTrigger::OnStateFailed) {
                continue;
            }
            if (transition.trigger == TransitionTrigger::OnEvent && !event_present(transition.event_tag)) {
                // The event was never queued: not eligible.
                continue;
            }
            handlers.push_back(Handler{state_index, transition_index, transition.priority});
        }
    }
    if (handlers.empty()) {
        return false;
    }
    // Insertion sort is stable and keeps the collection order for ties.
    for (usize index = 1; index < handlers.size(); ++index) {
        const Handler key = handlers[index];
        isize position = static_cast<isize>(index) - 1;
        while (position >= 0 &&
               handlers[static_cast<usize>(position)].priority < key.priority) {
            handlers[static_cast<usize>(position) + 1] = handlers[static_cast<usize>(position)];
            --position;
        }
        handlers[static_cast<usize>(position) + 1] = key;
    }

    for (const Handler& handler : handlers) {
        const State& state = state_at(handler.state_index);
        const Transition& transition = state.transitions[handler.transition_index];
        if (!conditions_pass(transition, run_context)) {
            continue;
        }
        arm_or_fire(run_context, handler.state_index, handler.transition_index, transition);
        return true;
    }
    // Nothing fired: every pending OnEvent tag stays queued for the next tick.
    return false;
}

void TrellisInstance::arm_or_fire(void* run_context, u32 state_index, u32 transition_index,
                                  const Transition& transition) {
    if (transition.delay > 0.0f) {
        for (const DelayedTransition& armed : delayed_) {
            if (armed.state_index == state_index && armed.transition_index == transition_index) {
                // Already armed; re-triggering during the delay is ignored.
                return;
            }
        }
        DelayedTransition armed;
        armed.state_index = state_index;
        armed.transition_index = transition_index;
        armed.event_tag = transition.event_tag;
        armed.time_left = transition.delay;
        delayed_.push_back(armed);
        return;
    }
    if (transition.trigger == TransitionTrigger::OnEvent) {
        // The event is consumed only when the transition actually fires.
        consume_event(transition.event_tag);
    }
    apply_transition(run_context, transition.target_state);
}

bool TrellisInstance::try_completion_transitions(void* run_context) {
    if (last_tick_status_ == TaskStatus::Running) {
        return false;
    }
    // Walk upward from the deepest completed state to the root. Only
    // transitions whose trigger matches the completion status are tested,
    // they cannot delay, and they are forced to normal priority. When several
    // states completed on this tick, the highest-priority match wins and the
    // first found (leaf-most) breaks ties.
    //

    // bottom frame that actually has a valid transition, and once one is found
    // the parent-frame scan STOPS. Child completions therefore win even if a
    // parent transition has higher priority, and no unnecessary parent
    // condition is evaluated (the debugger-warning analogue is the
    // parent_scans_skipped counter). Gate OFF keeps the full priority scan.
    const bool gated = completion_decision_fix_enabled();
    struct Candidate {
        u32 state_index;
        u32 transition_index;
        TransitionPriority priority;
    };
    Candidate best{0, 0, TransitionPriority::Low};
    bool found = false;
    bool stop_scan = false;
    for (usize depth = state_status_.size(); depth > 0; --depth) {
        const u32 state_index = active_[depth - 1];
        const TaskStatus status = state_status_[depth - 1];
        if (status == TaskStatus::Running) {
            continue;
        }
        const State& state = state_at(state_index);
        for (u32 transition_index = 0; transition_index < state.transitions.size();
             ++transition_index) {
            const Transition& transition = state.transitions[transition_index];
            if (!transition.enabled || transition.delay > 0.0f) {
                continue;
            }
            const bool matches =
                transition.trigger == TransitionTrigger::OnStateCompleted ||
                (transition.trigger == TransitionTrigger::OnStateSucceeded &&
                 status == TaskStatus::Succeeded) ||
                (transition.trigger == TransitionTrigger::OnStateFailed &&
                 status == TaskStatus::Failed);
            if (!matches) {
                continue;
            }
            detail::record_completion_transition_evaluated();
            if (!conditions_pass(transition, run_context)) {
                continue;
            }
            if (!found || best.priority < transition.priority) {
                best = Candidate{state_index, transition_index, transition.priority};
                found = true;
            }
            if (gated) {
                // Bottom-most valid transition wins; do not visit parent frames.
                stop_scan = true;
                break;
            }
        }
        if (stop_scan) {
            // depth - 1 frames above the chosen one were never scanned.
            detail::record_parent_scans_skipped(static_cast<u32>(depth - 1));
            break;
        }
    }
    if (found) {
        const State& state = state_at(best.state_index);
        apply_transition(run_context, state.transitions[best.transition_index].target_state);
        return true;
    }
    // Nothing matched on the active path: the tree has no continuation, so it
    // finishes as Failed (the reference requests the root state first; the
    // root has already been searched above).
    finish(run_context, TaskStatus::Failed);
    return true;
}

// ---------------------------------------------------------------------------
// Re-plan
// ---------------------------------------------------------------------------

void TrellisInstance::apply_transition(void* run_context, u32 target_state) {
    if (target_state == kCompleteSucceeded) {
        finish(run_context, TaskStatus::Succeeded);
        return;
    }
    if (target_state == kCompleteFailed) {
        finish(run_context, TaskStatus::Failed);
        return;
    }
    if (target_state >= asset_.states.size()) {
        WHALE_LOG_ERROR("trellis", "transition refused: target {} does not exist",
                      static_cast<u64>(target_state));
        return;
    }

    // The new path is the target's ancestor chain (root first).
    Array<u32> path;
    u32 index = target_state;
    u32 guard = 0;
    for (;;) {
        path.push_back(index);
        if (index == 0) {
            break;
        }
        u32 parent = 0;
        for (u32 candidate = 0; candidate < asset_.states.size(); ++candidate) {
            bool found = false;
            for (u32 child : asset_.states[candidate].children) {
                if (child == index) {
                    parent = candidate;
                    found = true;
                    break;
                }
            }
            if (found) {
                break;
            }
        }
        index = parent;
        if (++guard > kMaxActiveDepth) {
            WHALE_LOG_ERROR("trellis", "transition refused: the ancestor chain is too deep");
            return;
        }
    }
    for (usize position = 0; position < path.size() / 2; ++position) {
        const u32 swap = path[path.size() - 1 - position];
        path[path.size() - 1 - position] = path[position];
        path[position] = swap;
    }

    // The common prefix with the active path stays active; only the changed
    // suffix is exited and re-entered.
    usize common = 0;
    while (common < active_.size() && common < path.size() && active_[common] == path[common]) {
        ++common;
    }

    // Enter conditions of the newly entered suffix are tested before anything
    // is torn down, so a failing plan leaves the tree untouched.
    for (usize position = common; position < path.size(); ++position) {
        for (const ConditionBase* condition : state_at(path[position]).enter_conditions) {
            if (condition == nullptr || !condition->test(run_context)) {
                WHALE_LOG_ERROR("trellis",
                              "transition refused: enter condition failed for state {}",
                              static_cast<u64>(path[position]));
                return;
            }
        }
    }

    for (usize position = active_.size(); position > common; --position) {
        exit_state(run_context, active_[position - 1]);
    }
    active_.resize(common);
    for (usize position = common; position < path.size(); ++position) {
        active_.push_back(path[position]);
        state_status_.resize(active_.size());
        const TaskStatus entered = enter_state(run_context, path[position]);
        state_status_[active_.size() - 1] = entered;
        // A task that finishes during enter completes its state on this tick.
        last_tick_status_ = merge_status(last_tick_status_, entered);
    }
}

// ---------------------------------------------------------------------------
// Selection
// ---------------------------------------------------------------------------

std::optional<Array<u32>> TrellisInstance::select_path(void* run_context, u32 from_state) {
    if (from_state >= asset_.states.size()) {
        return std::nullopt;
    }
    Array<u32> path{from_state};
    u32 guard = 0;
    while (guard++ < kMaxActiveDepth + 1) {
        const State& state = state_at(path.back());
        if (state.behavior == SelectionBehavior::None) {
            return std::nullopt;
        }
        if (state.behavior == SelectionBehavior::TryEnterState) {
            return path;
        }
        if (state.behavior == SelectionBehavior::TryFollowTransitions) {
            // Follow the state's own tick transitions while selecting: the
            // first one whose conditions pass becomes the next state.
            bool followed = false;
            for (const Transition& transition : state.transitions) {
                if (!transition.enabled || transition.trigger != TransitionTrigger::OnTick) {
                    continue;
                }
                if (transition.target_state >= asset_.states.size()) {
                    continue;
                }
                if (conditions_pass(transition, run_context)) {
                    path.push_back(transition.target_state);
                    followed = true;
                    break;
                }
            }
            if (followed) {
                continue;
            }
            return path;
        }

        // Child selection: enter conditions run here (during selection), and a
        // failing child is skipped, not fatal.
        Array<u32> candidates;
        for (u32 child : state.children) {
            if (!state_at(child).enabled) {
                continue;
            }
            bool passes = true;
            for (const ConditionBase* condition : state_at(child).enter_conditions) {
                if (condition == nullptr || !condition->test(run_context)) {
                    passes = false;
                    break;
                }
            }
            if (passes) {
                candidates.push_back(child);
            }
        }
        if (candidates.empty()) {
            if (state.fallback == SelectionFallback::NextSelectableSibling && path.size() > 1) {
                // The caller (this state's parent loop) tries the next sibling.
                return std::nullopt;
            }
            if (state.fallback == SelectionFallback::NextSelectableSibling) {
                return path;
            }
            return std::nullopt;
        }

        u32 chosen = 0;
        switch (state.behavior) {
        case SelectionBehavior::TrySelectChildrenInOrder:
            chosen = candidates[0];
            break;
        case SelectionBehavior::TrySelectChildrenAtRandom: {
            const u32 roll = next_random() % candidates.size();
            chosen = candidates[static_cast<usize>(roll)];
            break;
        }
        case SelectionBehavior::TrySelectChildrenWithHighestUtility: {
            // Ties break by authored order (strictly greater wins).
            f32 best = state.utility ? state.utility(run_context) : 0.0f;
            chosen = candidates[0];
            for (u32 candidate : candidates) {
                const f32 score = state.utility ? state.utility(run_context) : 0.0f;
                if (score > best) {
                    best = score;
                    chosen = candidate;
                }
            }
            break;
        }
        default:
            chosen = candidates[0];
            break;
        }

        const std::optional<Array<u32>> sub = select_path(run_context, chosen);
        if (sub.has_value()) {
            for (u32 entry : *sub) {
                path.push_back(entry);
            }
            return path;
        }
        // The chosen child could not complete its own selection: try the
        // remaining candidates in order.
        for (u32 candidate : candidates) {
            if (candidate == chosen) {
                continue;
            }
            const std::optional<Array<u32>> next_sub = select_path(run_context, candidate);
            if (next_sub.has_value()) {
                for (u32 entry : *next_sub) {
                    path.push_back(entry);
                }
                return path;
            }
        }
        if (state.fallback == SelectionFallback::NextSelectableSibling && path.size() > 1) {
            return std::nullopt;
        }
        return path;
    }
    return path;
}

} // namespace whale::trellis

// ==== keystone internals (merged into Subsystem.cpp) ====

namespace whale::keystone::detail {

// Tags are kept sorted and unique so merging, containment and equality are
// plain ordered-array operations. Array has no iterator insert, so insert is
// push plus a sort and an in-place dedupe.
inline void tags_insert(TagSet& tags, const std::string& tag) {
    tags.push_back(tag);
    std::sort(tags.begin(), tags.end());
    usize unique = 1;
    for (usize index = 1; index < tags.size(); ++index) {
        if (tags[index] != tags[unique - 1]) {
            tags[unique++] = tags[index];
        }
    }
    while (tags.size() > unique) {
        tags.pop_back();
    }
}

inline void tags_erase(TagSet& tags, const std::string& tag) {
    for (usize index = 0; index < tags.size(); ++index) {
        if (tags[index] == tag) {
            for (usize shift = index + 1; shift < tags.size(); ++shift) {
                tags[shift - 1] = tags[shift];
            }
            tags.pop_back();
            return;
        }
    }
}

[[nodiscard]] inline bool tags_contains(const TagSet& tags, const std::string& tag) {
    for (const std::string& entry : tags) {
        if (entry == tag) {
            return true;
        }
    }
    return false;
}

// An empty query is permissive: it matches everything.
[[nodiscard]] inline bool query_matches(const TagQuery& query, const TagSet& tags) {
    if (query.is_empty()) {
        return true;
    }
    for (const std::string& required : query.require_all) {
        if (!tags_contains(tags, required)) {
            return false;
        }
    }
    for (const std::string& excluded : query.exclude_any) {
        if (tags_contains(tags, excluded)) {
            return false;
        }
    }
    return true;
}

[[nodiscard]] inline TagSet merged_tags(const TagSet& left, const TagSet& right) {
    TagSet merged = left;
    for (const std::string& tag : right) {
        tags_insert(merged, tag);
    }
    return merged;
}

// Any-of overlap between the slot's behavior keys and the request's keys. An
// empty request list does not filter.
[[nodiscard]] inline bool behavior_keys_overlap(const Array<std::string>& slot_keys,
                                                const Array<std::string>& request_keys) {
    if (request_keys.empty()) {
        return true;
    }
    for (const std::string& key : slot_keys) {
        for (const std::string& requested : request_keys) {
            if (key == requested) {
                return true;
            }
        }
    }
    return false;
}

[[nodiscard]] inline bool finite_vec(const Vec3& value) {
    return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
}

} // namespace whale::keystone::detail

// ==== Keystone.cpp (merged into Subsystem) ====



namespace whale::keystone {

bool Definition::is_valid() const {
    if (slots.empty() || slots.size() > kMaxSlotsPerObject) {
        return false;
    }
    if (!detail::finite_vec(bounds_extent) || bounds_extent.x < 0.0f || bounds_extent.y < 0.0f ||
        bounds_extent.z < 0.0f) {
        return false;
    }
    for (const SlotDefinition& slot : slots) {
        if (!detail::finite_vec(slot.offset)) {
            return false;
        }
        if (slot.user_query.require_all.size() + slot.user_query.exclude_any.size() >
            kMaxTagQueryTerms) {
            return false;
        }
        if (slot.behavior_keys.size() > kMaxBehaviorKeys) {
            return false;
        }
    }
    if (user_query.require_all.size() + user_query.exclude_any.size() > kMaxTagQueryTerms) {
        return false;
    }
    return true;
}

ObjectId KeystoneRegistry::register_object(const Definition& definition, const Vec3& position) {
    if (!definition.is_valid()) {
        WHALE_LOG_ERROR("keystone",
                      "register_object refused: definition has no valid slots, non-finite "
                      "geometry, or is over the per-object caps");
        return kInvalidObjectId;
    }
    if (!detail::finite_vec(position)) {
        WHALE_LOG_ERROR("keystone", "register_object refused: non-finite position");
        return kInvalidObjectId;
    }
    if (definitions_.size() >= kMaxObjects) {
        WHALE_LOG_ERROR("keystone", "register_object refused: registry is full ({} objects)",
                      static_cast<u64>(definitions_.size()));
        return kInvalidObjectId;
    }

 // Object ids are monotonic starting at 1 and never repeat within a registry,
 // which also keeps order_ sorted for free.
    const ObjectId id = static_cast<ObjectId>(definitions_.size() + 1);
    definitions_.push_back(definition);

    Runtime runtime;
    runtime.position = position;
    runtime.slots.reserve(definition.slots.size());
    for (const SlotDefinition& slot : definition.slots) {
        RuntimeSlot runtime_slot;
        runtime_slot.slot_enabled = slot.enabled;
        runtime.slots.push_back(runtime_slot);
    }

    runtimes_.insert_or_assign(id, std::move(runtime));
    order_.push_back(id);
    grid_insert(id, AABB::from_center_extents(position, definition.bounds_extent));
    return id;
}

bool KeystoneRegistry::unregister_object(ObjectId id) {
    Runtime* runtime = find_runtime(id);
    if (runtime == nullptr) {
        return false;
    }
    const u32 slot_count = static_cast<u32>(runtime->slots.size());
    for (u32 slot_index = 0; slot_index < slot_count; ++slot_index) {
 // Teardown aborts every claim, occupied included, firing the invalidation
 // callback with the pre-release state before the slot resets.
        abort_slot(id, slot_index, *runtime);
    }
    const usize definition_index = static_cast<usize>(id - 1);
    grid_remove(id,
                AABB::from_center_extents(runtime->position,
                                          definitions_[definition_index].bounds_extent));
    runtimes_.erase(id);
    for (usize index = 0; index < order_.size(); ++index) {
        if (order_[index] == id) {
            for (usize shift = index + 1; shift < order_.size(); ++shift) {
                order_[shift - 1] = order_[shift];
            }
            order_.pop_back();
            break;
        }
    }
    return true;
}

bool KeystoneRegistry::unregister_object_and_reset(ObjectId& id) {
 // The reset follows the removal, and only a removal that actually happened. the reference's
 // version of the same rule sets the handle before it deallocates the entry, so the
 // handle can never outlive the entry it named.
    if (!unregister_object(id)) {
        return false;
    }
    id = kInvalidObjectId;
    return true;
}

bool KeystoneRegistry::is_object_valid(ObjectId id) const {
    return find_runtime(id) != nullptr;
}

u32 KeystoneRegistry::object_count() const {
    return static_cast<u32>(runtimes_.size());
}

bool KeystoneRegistry::update_position(ObjectId id, const Vec3& position) {
    Runtime* runtime = find_runtime(id);
    if (runtime == nullptr || !detail::finite_vec(position)) {
        return false;
    }
    const Definition& definition = definitions_[static_cast<usize>(id - 1)];
    grid_remove(id, AABB::from_center_extents(runtime->position, definition.bounds_extent));
    runtime->position = position;
    grid_insert(id, AABB::from_center_extents(position, definition.bounds_extent));
 // A position update re-inserts the object and aborts no claim.
    return true;
}

bool KeystoneRegistry::set_object_enabled(ObjectId id, bool enabled) {
    return set_object_enabled_for_reason(id, EnableReason::Gameplay, enabled);
}

bool KeystoneRegistry::set_object_enabled_for_reason(ObjectId id, EnableReason reason, bool enabled) {
    Runtime* runtime = find_runtime(id);
    if (runtime == nullptr) {
        return false;
    }
    const u16 mask = static_cast<u16>(reason);
    if (enabled) {
        runtime->disable_reasons = static_cast<u16>(runtime->disable_reasons & static_cast<u16>(~mask));
    } else {
        runtime->disable_reasons = static_cast<u16>(runtime->disable_reasons | mask);
    }
    return true;
}

bool KeystoneRegistry::is_object_enabled(ObjectId id) const {
    const Runtime* runtime = find_runtime(id);
    return runtime != nullptr && runtime->disable_reasons == 0;
}

bool KeystoneRegistry::is_enabled_for_reason(ObjectId id, EnableReason reason) const {
    const Runtime* runtime = find_runtime(id);
    if (runtime == nullptr) {
        return false;
    }
    const u16 mask = static_cast<u16>(reason);
    return (runtime->disable_reasons & mask) == 0;
}

bool KeystoneRegistry::set_slot_enabled(const SlotHandle& handle, bool enabled) {
    Runtime* runtime = find_runtime(handle.object);
    if (runtime == nullptr || handle.slot_index >= runtime->slots.size()) {
        return false;
    }
    RuntimeSlot& slot = runtime->slots[handle.slot_index];
 // The returned value is the previous combined state (slot AND object).
    const bool previous = slot.slot_enabled && runtime->disable_reasons == 0;
    slot.slot_enabled = enabled;
    return previous;
}

bool KeystoneRegistry::add_tag(ObjectId id, std::string_view tag) {
    Runtime* runtime = find_runtime(id);
    if (runtime == nullptr || tag.empty()) {
        return false;
    }
    detail::tags_insert(runtime->instance_tags, std::string(tag));
    return true;
}

bool KeystoneRegistry::remove_tag(ObjectId id, std::string_view tag) {
    Runtime* runtime = find_runtime(id);
    if (runtime == nullptr) {
        return false;
    }
    detail::tags_erase(runtime->instance_tags, std::string(tag));
    return true;
}

} // namespace whale::keystone

// ==== KeystoneQuery.cpp (merged into Subsystem) ====




namespace whale::keystone {

// ---------------------------------------------------------------------------
// Handle resolution
// ---------------------------------------------------------------------------

const KeystoneRegistry::Runtime* KeystoneRegistry::find_runtime(ObjectId id) const {
    if (id == kInvalidObjectId || id > definitions_.size()) {
        return nullptr;
    }
    return runtimes_.find(id);
}

KeystoneRegistry::Runtime* KeystoneRegistry::find_runtime(ObjectId id) {
    if (id == kInvalidObjectId || id > definitions_.size()) {
        return nullptr;
    }
    return runtimes_.find(id);
}

// ---------------------------------------------------------------------------
// Claim lifecycle
// ---------------------------------------------------------------------------

bool KeystoneRegistry::can_be_claimed(const SlotHandle& handle, ClaimPriority priority) const {
    const Runtime* runtime = find_runtime(handle.object);
    if (runtime == nullptr || handle.slot_index >= runtime->slots.size()) {
        return false;
    }
    const RuntimeSlot& slot = runtime->slots[handle.slot_index];
    if (!slot.slot_enabled || runtime->disable_reasons != 0) {
        return false;
    }
    return slot.state == SlotState::Free ||
           (slot.state == SlotState::Claimed && slot.claimed_priority < priority);
}

ClaimHandle KeystoneRegistry::claim(const SlotHandle& handle, ClaimPriority priority) {
    Runtime* runtime = find_runtime(handle.object);
    if (runtime == nullptr || handle.slot_index >= runtime->slots.size()) {
        return {};
    }
    RuntimeSlot& slot = runtime->slots[handle.slot_index];
    if (!slot.slot_enabled || runtime->disable_reasons != 0) {
        return {};
    }

    const bool preempt = slot.state == SlotState::Claimed && slot.claimed_priority < priority;
    if (slot.state != SlotState::Free && !preempt) {
        // Same-priority or occupied: claiming fails, and nothing changes.
        return {};
    }
    if (preempt) {
        abort_slot(handle.object, handle.slot_index, *runtime);
    }

    if (next_user_ == kInvalidUserId) {
        WHALE_LOG_ERROR("keystone", "claim refused: user ids exhausted");
        return {};
    }
    slot.state = SlotState::Claimed;
    slot.user = next_user_;
    slot.claimed_priority = priority;
    ++next_user_;
    return ClaimHandle{handle.object, handle.slot_index, slot.user};
}

bool KeystoneRegistry::occupy(const ClaimHandle& handle) {
    Runtime* runtime = find_runtime(handle.object);
    if (runtime == nullptr || handle.slot_index >= runtime->slots.size()) {
        return false;
    }
    RuntimeSlot& slot = runtime->slots[handle.slot_index];
    if (slot.state != SlotState::Claimed || slot.user != handle.user) {
        // A foreign or expired handle can never occupy a slot.
        return false;
    }
    // Occupancy ends preemption; the registered invalidation callback stays
    // installed so a later teardown can still fire it.
    slot.state = SlotState::Occupied;
    return true;
}

bool KeystoneRegistry::release(const ClaimHandle& handle) {
    Runtime* runtime = find_runtime(handle.object);
    if (runtime == nullptr || handle.slot_index >= runtime->slots.size()) {
        return false;
    }
    RuntimeSlot& slot = runtime->slots[handle.slot_index];
    if (slot.state != SlotState::Claimed && slot.state != SlotState::Occupied) {
        WHALE_LOG_ERROR("keystone", "release refused: slot {} is not claimed or occupied",
                      static_cast<u64>(handle.slot_index));
        return false;
    }
    if (slot.user != handle.user) {
        WHALE_LOG_ERROR("keystone",
                      "release refused: user {} does not own slot {} (held by {})",
                      static_cast<u64>(handle.user), static_cast<u64>(handle.slot_index),
                      static_cast<u64>(slot.user));
        return false;
    }
    slot.state = SlotState::Free;
    slot.user = kInvalidUserId;
    slot.claimed_priority = ClaimPriority::None;
    slot.on_invalidated = nullptr;
    return true;
}

std::optional<SlotState> KeystoneRegistry::slot_state(const SlotHandle& handle) const {
    const Runtime* runtime = find_runtime(handle.object);
    if (runtime == nullptr || handle.slot_index >= runtime->slots.size()) {
        return std::nullopt;
    }
    return runtime->slots[handle.slot_index].state;
}

bool KeystoneRegistry::is_claim_valid(const ClaimHandle& handle) const {
    const Runtime* runtime = find_runtime(handle.object);
    if (runtime == nullptr || handle.slot_index >= runtime->slots.size()) {
        return false;
    }
    const RuntimeSlot& slot = runtime->slots[handle.slot_index];
    return slot.user == handle.user &&
           (slot.state == SlotState::Claimed || slot.state == SlotState::Occupied);
}

Vec3 KeystoneRegistry::slot_position(const SlotHandle& handle) const {
    const Runtime* runtime = find_runtime(handle.object);
    if (runtime == nullptr || handle.slot_index >= runtime->slots.size()) {
        return {};
    }
    const Definition& definition = definitions_[static_cast<usize>(handle.object - 1)];
    return runtime->position + definition.slots[handle.slot_index].offset;
}

bool KeystoneRegistry::install_invalidation_callback(const ClaimHandle& handle,
                                                     InvalidatedCallback callback) {
    Runtime* runtime = find_runtime(handle.object);
    if (runtime == nullptr || handle.slot_index >= runtime->slots.size()) {
        return false;
    }
    RuntimeSlot& slot = runtime->slots[handle.slot_index];
    if (slot.state == SlotState::Free || slot.user != handle.user) {
        return false;
    }
    slot.on_invalidated = std::move(callback);
    return true;
}

void KeystoneRegistry::abort_slot(ObjectId id, u32 slot_index, Runtime& runtime) {
    if (slot_index >= runtime.slots.size()) {
        return;
    }
    RuntimeSlot& slot = runtime.slots[slot_index];
    if (slot.state == SlotState::Free) {
        return;
    }
    const ClaimHandle claim{id, slot_index, slot.user};
    const SlotState previous = slot.state;
    if (slot.on_invalidated) {
        // Fire before the reset so the callback sees the pre-release state.
        slot.on_invalidated(claim, previous);
    }
    slot.state = SlotState::Free;
    slot.user = kInvalidUserId;
    slot.claimed_priority = ClaimPriority::None;
    slot.on_invalidated = nullptr;
}

// ---------------------------------------------------------------------------
// Filtering
// ---------------------------------------------------------------------------

bool KeystoneRegistry::slot_matches(ObjectId id, const Runtime& runtime, u32 slot_index,
                                    const SlotQuery& filter) const {
    const Definition& definition = definitions_[static_cast<usize>(id - 1)];
    const SlotDefinition& slot_definition = definition.slots[slot_index];
    const RuntimeSlot& slot = runtime.slots[slot_index];

    if (!slot.slot_enabled || runtime.disable_reasons != 0) {
        return false;
    }
    // Claim priority gate: free slots always qualify; a claimed slot only when
    // it is held at a strictly lower priority than the request asks for.
    if (slot.state == SlotState::Occupied) {
        return false;
    }
    if (slot.state == SlotState::Claimed && !(slot.claimed_priority < filter.claim_priority)) {
        return false;
    }

    // Activity tags: object tags (authored plus runtime instance tags) merged
    // with slot tags per the definition's policy.
    const TagSet object_tags = detail::merged_tags(definition.tags, runtime.instance_tags);
    TagSet activity_tags = object_tags;
    switch (definition.merge_policy) {
    case TagMergePolicy::Combine:
        activity_tags = detail::merged_tags(object_tags, slot_definition.tags);
        break;
    case TagMergePolicy::Override:
        if (!slot_definition.tags.empty()) {
            activity_tags = slot_definition.tags;
        }
        break;
    }
    if (!detail::query_matches(filter.activity_requirements, activity_tags)) {
        return false;
    }

    // User tags: the request's tags run against the object/slot queries per the
    // filtering policy.
    switch (definition.filter_policy) {
    case TagFilterPolicy::NoFilter:
        break;
    case TagFilterPolicy::Combine:
        if (!detail::query_matches(definition.user_query, filter.user_tags) ||
            !detail::query_matches(slot_definition.user_query, filter.user_tags)) {
            return false;
        }
        break;
    case TagFilterPolicy::Override:
        if (!slot_definition.user_query.is_empty()) {
            if (!detail::query_matches(slot_definition.user_query, filter.user_tags)) {
                return false;
            }
        } else if (!detail::query_matches(definition.user_query, filter.user_tags)) {
            return false;
        }
        break;
    }

    return detail::behavior_keys_overlap(slot_definition.behavior_keys, filter.behavior_keys);
}

void KeystoneRegistry::append_matching_slots(ObjectId id, QueryOutput& output,
                                             const SlotQuery& filter) const {
    const Runtime* runtime = find_runtime(id);
    if (runtime == nullptr) {
        return;
    }
    const u32 slot_count = static_cast<u32>(runtime->slots.size());
    for (u32 slot_index = 0; slot_index < slot_count; ++slot_index) {
        if (output.result.size() >= kMaxQueryResults) {
            output.truncated = true;
            return;
        }
        if (slot_matches(id, *runtime, slot_index, filter)) {
            output.result.push_back(SlotHandle{id, slot_index});
        }
    }
}

// ---------------------------------------------------------------------------
// Spatial grid (uniform, XZ)
// ---------------------------------------------------------------------------

void KeystoneRegistry::grid_insert(ObjectId id, const AABB& bounds) {
    const i32 min_x = static_cast<i32>(std::floor(bounds.min.x / kGridCellSize));
    const i32 max_x = static_cast<i32>(std::floor(bounds.max.x / kGridCellSize));
    const i32 min_z = static_cast<i32>(std::floor(bounds.min.z / kGridCellSize));
    const i32 max_z = static_cast<i32>(std::floor(bounds.max.z / kGridCellSize));
    for (i32 x = min_x; x <= max_x; ++x) {
        for (i32 z = min_z; z <= max_z; ++z) {
            Array<ObjectId>& cell = cells_[CellKey{x, z}];
            bool present = false;
            for (ObjectId entry : cell) {
                if (entry == id) {
                    present = true;
                    break;
                }
            }
            if (!present) {
                cell.push_back(id);
            }
        }
    }
}

void KeystoneRegistry::grid_remove(ObjectId id, const AABB& bounds) {
    const i32 min_x = static_cast<i32>(std::floor(bounds.min.x / kGridCellSize));
    const i32 max_x = static_cast<i32>(std::floor(bounds.max.x / kGridCellSize));
    const i32 min_z = static_cast<i32>(std::floor(bounds.min.z / kGridCellSize));
    const i32 max_z = static_cast<i32>(std::floor(bounds.max.z / kGridCellSize));
    for (i32 x = min_x; x <= max_x; ++x) {
        for (i32 z = min_z; z <= max_z; ++z) {
            const CellKey key{x, z};
            Array<ObjectId>* cell = cells_.find(key);
            if (cell == nullptr) {
                continue;
            }
            for (usize index = 0; index < cell->size(); ++index) {
                if ((*cell)[index] == id) {
                    for (usize shift = index + 1; shift < cell->size(); ++shift) {
                        (*cell)[shift - 1] = (*cell)[shift];
                    }
                    cell->pop_back();
                    break;
                }
            }
            if (cell->empty()) {
                cells_.erase(key);
            }
        }
    }
}

void KeystoneRegistry::collect_grid_candidates(const AABB& box, Array<ObjectId>& ids) const {
    const i32 min_x = static_cast<i32>(std::floor(box.min.x / kGridCellSize));
    const i32 max_x = static_cast<i32>(std::floor(box.max.x / kGridCellSize));
    const i32 min_z = static_cast<i32>(std::floor(box.min.z / kGridCellSize));
    const i32 max_z = static_cast<i32>(std::floor(box.max.z / kGridCellSize));
    for (i32 x = min_x; x <= max_x; ++x) {
        for (i32 z = min_z; z <= max_z; ++z) {
            const Array<ObjectId>* cell = cells_.find(CellKey{x, z});
            if (cell == nullptr) {
                continue;
            }
            for (ObjectId entry : *cell) {
                ids.push_back(entry);
            }
        }
    }
    // The grid may return an object more than once and in any order; the query
    // contract requires a deterministic (id, slot) order.
    std::sort(ids.begin(), ids.end());
    usize unique = 1;
    for (usize index = 1; index < ids.size(); ++index) {
        if (ids[index] != ids[unique - 1]) {
            ids[unique++] = ids[index];
        }
    }
    while (ids.size() > unique) {
        ids.pop_back();
    }
}

// ---------------------------------------------------------------------------
// Queries
// ---------------------------------------------------------------------------

Array<SlotHandle> KeystoneRegistry::find(const AABB& box, const SlotQuery& filter) const {
    if (!box.is_valid()) {
        WHALE_LOG_ERROR("keystone", "find refused: the query box is not valid");
        return {};
    }
    Array<ObjectId> candidates;
    collect_grid_candidates(box, candidates);

    QueryOutput output;
    for (ObjectId id : candidates) {
        const Runtime* runtime = find_runtime(id);
        if (runtime == nullptr) {
            continue;
        }
        // Broad phase may report a cell overlap; the exact contract is that the
        // object's origin is inside the query box.
        if (!box.contains(runtime->position)) {
            continue;
        }
        append_matching_slots(id, output, filter);
        if (output.result.size() >= kMaxQueryResults) {
            output.truncated = true;
            break;
        }
    }
    if (output.truncated) {
        WHALE_LOG_WARN("keystone", "find truncated at {} results", static_cast<u64>(kMaxQueryResults));
    }
    return output.result;
}

Array<SlotHandle> KeystoneRegistry::find_all(const SlotQuery& filter) const {
    QueryOutput output;
    for (ObjectId id : order_) {
        append_matching_slots(id, output, filter);
        if (output.result.size() >= kMaxQueryResults) {
            output.truncated = true;
            break;
        }
    }
    return output.result;
}

Array<SlotHandle> KeystoneRegistry::find_slots(ObjectId id, const SlotQuery& filter) const {
    QueryOutput output;
    append_matching_slots(id, output, filter);
    return output.result;
}

} // namespace whale::keystone

// ==== Notnull.cpp (merged into Subsystem) ====

// Header-only templates; this translation unit exists so the library
// has a source file like its siblings and so the header is compiled
// standalone in TU isolation.

// ==== Uid.cpp (merged into Subsystem) ====


namespace whale::uid {
namespace {

char hex_digit(u32 nibble, bool lower) {
    const char* table = lower ? "0123456789abcdef" : "0123456789ABCDEF";
    return table[nibble & 0xFu];
}

void append_hex(std::string& out, u32 value, int digits, bool lower) {
    for (int shift = (digits - 1) * 4; shift >= 0; shift -= 4) {
        out.push_back(hex_digit(value >> static_cast<u32>(shift), lower));
    }
}

int hex_value(char c) {
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    if (c >= 'A' && c <= 'F') {
        return c - 'A' + 10;
    }
    if (c >= 'a' && c <= 'f') {
        return c - 'a' + 10;
    }
    return -1;
}

// Reads `count` hex digits starting at `pos`; nullopt on any non-hex.
std::optional<u32> read_hex(std::string_view text, usize pos, usize count) {
    if (pos + count > text.size()) {
        return std::nullopt;
    }
    u32 value = 0;
    for (usize i = 0; i < count; ++i) {
        const int digit = hex_value(text[pos + i]);
        if (digit < 0) {
            return std::nullopt;
        }
        value = (value << 4u) | static_cast<u32>(digit);
    }
    return value;
}

bool all_hex_with_hyphens(std::string_view text, const usize* hyphen_at, usize hyphen_count) {
    usize h = 0;
    for (usize i = 0; i < text.size(); ++i) {
        if (h < hyphen_count && i == hyphen_at[h]) {
            if (text[i] != '-') {
                return false;
            }
            ++h;
        } else if (hex_value(text[i]) < 0) {
            return false;
        }
    }
    return h == hyphen_count;
}

// Parses hex digits ignoring hyphens at the given offsets.
std::optional<Uid> parse_grouped(std::string_view text, const usize* hyphen_at,
                                 usize hyphen_count) {
    if (!all_hex_with_hyphens(text, hyphen_at, hyphen_count)) {
        return std::nullopt;
    }
    std::string digits;
    digits.reserve(32);
    for (const char c : text) {
        if (c != '-') {
            digits.push_back(c);
        }
    }
    if (digits.size() != 32) {
        return std::nullopt;
    }
    Uid out;
    const auto w0 = read_hex(digits, 0, 8);
    const auto w1 = read_hex(digits, 8, 8);
    const auto w2 = read_hex(digits, 16, 8);
    const auto w3 = read_hex(digits, 24, 8);
    if (!w0 || !w1 || !w2 || !w3) {
        return std::nullopt;
    }
    out.a = *w0;
    out.b = *w1;
    out.c = *w2;
    out.d = *w3;
    return out;
}

} // namespace

std::string Uid::to_string(Format format) const {
    std::string out;
    switch (format) {
        case Format::Digits:
            append_hex(out, a, 8, false);
            append_hex(out, b, 8, false);
            append_hex(out, c, 8, false);
            append_hex(out, d, 8, false);
            return out;
        case Format::DigitsLower:
            append_hex(out, a, 8, true);
            append_hex(out, b, 8, true);
            append_hex(out, c, 8, true);
            append_hex(out, d, 8, true);
            return out;
        case Format::DigitsWithHyphens:
        case Format::DigitsWithHyphensLower:
        case Format::DigitsWithHyphensInBraces:
        case Format::DigitsWithHyphensInParentheses: {
            const bool lower = format == Format::DigitsWithHyphensLower;
            if (format == Format::DigitsWithHyphensInBraces) {
                out.push_back('{');
            } else if (format == Format::DigitsWithHyphensInParentheses) {
                out.push_back('(');
            }
            append_hex(out, a, 8, lower);
            out.push_back('-');
            append_hex(out, b >> 16u, 4, lower);
            out.push_back('-');
            append_hex(out, b & 0xFFFFu, 4, lower);
            out.push_back('-');
            append_hex(out, c >> 16u, 4, lower);
            out.push_back('-');
            append_hex(out, c & 0xFFFFu, 4, lower);
            append_hex(out, d, 8, lower);
            if (format == Format::DigitsWithHyphensInBraces) {
                out.push_back('}');
            } else if (format == Format::DigitsWithHyphensInParentheses) {
                out.push_back(')');
            }
            return out;
        }
        case Format::HexValuesInBraces: {
            out += "{0x";
            append_hex(out, a, 8, false);
            out += ",0x";
            append_hex(out, b >> 16u, 4, false);
            out += ",0x";
            append_hex(out, b & 0xFFFFu, 4, false);
            out += ",{0x";
            append_hex(out, (c >> 24u) & 0xFFu, 2, false);
            const u32 tail[2] = {c, d};
            // Data4: the eight bytes of C then D, most-significant first
            // (the C byte just appended is the first of them).
            for (int word = 0; word < 2; ++word) {
                for (int byte_index = 3; byte_index >= 0; --byte_index) {
                    if (word == 0 && byte_index == 3) {
                        continue;
                    }
                    out += ",0x";
                    append_hex(out, (tail[word] >> (byte_index * 8)) & 0xFFu, 2, false);
                }
            }
            out += "}}";
            return out;
        }
        case Format::UniqueObjectGuid:
            append_hex(out, a, 8, false);
            out.push_back('-');
            append_hex(out, b, 8, false);
            out.push_back('-');
            append_hex(out, c, 8, false);
            out.push_back('-');
            append_hex(out, d, 8, false);
            return out;
    }
    return out;
}

std::optional<Uid> Uid::parse(std::string_view text) {
    if (text.empty()) {
        return std::nullopt;
    }
    // Braced / parenthesized hyphenated forms.
    if (text.size() == 38 && ((text.front() == '{' && text.back() == '}') ||
                              (text.front() == '(' && text.back() == ')'))) {
        static constexpr usize kHyphens[4] = {8, 13, 18, 23};
        return parse_grouped(text.substr(1, 36), kHyphens, 4);
    }
    if (text.size() == 32) {
        return parse_grouped(text, nullptr, 0);
    }
    if (text.size() == 36) {
        static constexpr usize kHyphens[4] = {8, 13, 18, 23};
        return parse_grouped(text, kHyphens, 4);
    }
    if (text.size() == 35) {
        static constexpr usize kHyphens[3] = {8, 17, 26};
        return parse_grouped(text, kHyphens, 3);
    }
    return std::nullopt;
}

std::optional<Uid> Uid::from_bytes(std::span<const u8> bytes) {
    if (bytes.size() != 16) {
        return std::nullopt;
    }
    Uid out;
    u32* words[4] = {&out.a, &out.b, &out.c, &out.d};
    for (usize i = 0; i < 4; ++i) {
        *words[i] = (static_cast<u32>(bytes[i * 4 + 0]) << 24u) |
                    (static_cast<u32>(bytes[i * 4 + 1]) << 16u) |
                    (static_cast<u32>(bytes[i * 4 + 2]) << 8u) |
                    static_cast<u32>(bytes[i * 4 + 3]);
    }
    return out;
}

u64 Uid::hash() const noexcept {
    u64 h = 1469598103934665603ull;
    const std::array<u8, 16> bytes = to_bytes();
    for (const u8 byte : bytes) {
        h ^= byte;
        h *= 1099511628211ull;
    }
    return h;
}

Uid Uid::make_seeded(DeterministicRng& rng) {
    Uid out;
    do {
        out.a = rng.next_u32();
        out.b = rng.next_u32();
        out.c = rng.next_u32();
        out.d = rng.next_u32();
    } while (!out.is_valid());
    return out;
}

Uid Uid::make_fresh() {
    std::random_device device;
    std::mt19937_64 engine((static_cast<u64>(device()) << 32u) ^ device());
    Uid out;
    do {
        out.a = static_cast<u32>(engine());
        out.b = static_cast<u32>(engine());
        out.c = static_cast<u32>(engine());
        out.d = static_cast<u32>(engine());
    } while (!out.is_valid());
    return out;
}

} // namespace whale::uid

// ==== UnionFind.cpp (merged into Subsystem) ====


namespace whale::unionfind {

void DisjointSet::init(usize count) {
    parents_.assign(count, 0);
    sizes_.assign(count, 1);
    for (usize i = 0; i < count; ++i) {
        parents_[i] = static_cast<Id>(i);
    }
    set_count_ = count;
}

DisjointSet::Id DisjointSet::add_node() {
    const auto id = static_cast<Id>(parents_.size());
    parents_.push_back(id);
    sizes_.push_back(1);
    ++set_count_;
    return id;
}

DisjointSet::Id DisjointSet::find(Id id) {
    if (id >= parents_.size()) {
        return kInvalid;
    }
    Id root = id;
    while (parents_[root] != root) {
        root = parents_[root];
    }
    // Path halving on the way back down is folded into a second walk:
    // point every node on the path straight at the root.
    while (parents_[id] != id) {
        const Id next = parents_[id];
        parents_[id] = root;
        id = next;
    }
    return root;
}

DisjointSet::Id DisjointSet::find_root(Id id) const {
    if (id >= parents_.size()) {
        return kInvalid;
    }
    while (parents_[id] != id) {
        id = parents_[id];
    }
    return id;
}

bool DisjointSet::unite(Id a, Id b) {
    const Id root_a = find(a);
    const Id root_b = find(b);
    if (root_a == kInvalid || root_b == kInvalid || root_a == root_b) {
        return false;
    }
    Id big = root_a;
    Id small = root_b;
    if (sizes_[big] < sizes_[small]) {
        std::swap(big, small);
    }
    parents_[small] = big;
    sizes_[big] += sizes_[small];
    --set_count_;
    return true;
}

bool DisjointSet::connected(Id a, Id b) const {
    if (a >= parents_.size() || b >= parents_.size()) {
        return false;
    }
    return find_root(a) == find_root(b);
}

usize DisjointSet::component_size(Id id) const {
    const Id root = find_root(id);
    return root == kInvalid ? 0 : sizes_[root];
}

std::vector<std::vector<DisjointSet::Id>> DisjointSet::groups(usize min_size) const {
    std::unordered_map<Id, usize> group_index; // root -> position in result
    std::vector<std::vector<Id>> result;
    // First pass: bucket members per root in first-appearance order.
    for (usize i = 0; i < parents_.size(); ++i) {
        const Id id = static_cast<Id>(i);
        const Id root = find_root(id);
        const auto [it, inserted] = group_index.try_emplace(root, result.size());
        if (inserted) {
            result.push_back({});
        }
        result[it->second].push_back(id);
    }
    // Keep only groups past the size floor, preserving encounter order.
    std::vector<std::vector<Id>> kept;
    for (std::vector<Id>& group : result) {
        if (group.size() >= std::max<usize>(min_size, 1)) {
            kept.push_back(std::move(group));
        }
    }
    return kept;
}

} // namespace whale::unionfind

// ==== MixerImage.cpp (merged into Subsystem) ====

namespace whale::mixer {

void apply_channel_mixer(std::vector<Vec3>& image, int width, int height, const Matrix3& matrix) {
    if (width <= 0 || height <= 0 ||
        image.size() != static_cast<usize>(width) * static_cast<usize>(height)) {
        return;
    }
    for (Vec3& pixel : image) {
        pixel = apply_matrix(pixel, matrix);
    }
}

void apply_monochrome(std::vector<Vec3>& image, int width, int height, const Vec3& weights) {
    if (width <= 0 || height <= 0 ||
        image.size() != static_cast<usize>(width) * static_cast<usize>(height)) {
        return;
    }
    for (Vec3& pixel : image) {
        pixel = monochrome(pixel, weights);
    }
}

} // namespace whale::mixer

// ==== MixerMatrix.cpp (merged into Subsystem) ====


namespace whale::mixer {
namespace {

f32 finite_or_zero(f32 value) { return std::isfinite(value) ? value : 0.0f; }

f32 saturate(f32 value) { return std::clamp(finite_or_zero(value), 0.0f, 1.0f); }

} // namespace

Vec3 apply_matrix(const Vec3& color, const Matrix3& matrix) {
    const f32 in[3] = {finite_or_zero(color.x), finite_or_zero(color.y), finite_or_zero(color.z)};
    f32 out[3] = {0.0f, 0.0f, 0.0f};
    for (int row = 0; row < 3; ++row) {
        f32 sum = 0.0f;
        for (int col = 0; col < 3; ++col) {
            sum += finite_or_zero(matrix[static_cast<usize>(row * 3 + col)]) * in[col];
        }
        out[row] = saturate(sum);
    }
    return Vec3{out[0], out[1], out[2]};
}

Vec3 monochrome(const Vec3& color, const Vec3& weights) {
    const f32 grey = finite_or_zero(color.x) * finite_or_zero(weights.x) +
                     finite_or_zero(color.y) * finite_or_zero(weights.y) +
                     finite_or_zero(color.z) * finite_or_zero(weights.z);
    const f32 clamped = saturate(grey);
    return Vec3{clamped, clamped, clamped};
}

} // namespace whale::mixer

