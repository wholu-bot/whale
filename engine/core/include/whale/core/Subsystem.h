#pragma once

// Runtime services (architecture step 1: the class model's service level).
//
// A subsystem is a process-lifetime service with an explicit lifecycle, not a global singleton bag. The
// shape comes from what a mature engine's service level actually needs (read at depth 1, no names reused):
// a host decides whether an instance should exist at all, creation happens in a declared order, teardown
// happens in reverse, and the collection owns the object so nothing can reach a half-initialised service
// through a static accessor.
//
// Rules every subclass follows:
//  * `should_create()` may refuse (headless run, cooked build, missing device). Callers must then treat the
//    service as absent, never as a broken one.
//  * `initialize()` returns false and logs why on failure. A service that failed is destroyed, not kept.
//  * `shutdown()` is idempotent; the collection calls it in reverse creation order.
//  * No `instance()` accessor. A subsystem is reached through the collection that owns it, so lifetime is
//    visible at the call site.

#include "whale/core/Config.h"

#include <memory>
#include <string>
#include <span>
#include <string_view>
#include <utility>
#include <vector>
#include "whale/core/Array.h"
#include "whale/core/DeterministicRng.h"
#include "whale/core/HashMap.h"
#include "whale/core/Log.h"
#include "whale/math/AABB.h"
#include "whale/math/Math.h"
#include "whale/math/Vec.h"
#include <array>
#include <condition_variable>
#include <cstddef>
#include <cstdlib>
#include <functional>
#include <future>
#include <mutex>
#include <optional>
#include <queue>
#include <thread>
#include <type_traits>

namespace whale {

// Base class. Instances are owned by `SubsystemCollection`; a subclass declares its dependency on another
// subsystem by name in `dependencies()` so creation order is data, not a comment.
class Subsystem {
public:
    Subsystem() = default;
    virtual ~Subsystem() = default;
    Subsystem(const Subsystem&) = delete;
    Subsystem& operator=(const Subsystem&) = delete;
    Subsystem(Subsystem&&) = delete;
    Subsystem& operator=(Subsystem&&) = delete;

    [[nodiscard]] virtual std::string_view name() const = 0;

    // Refusal point. Called by the collection before any allocation; a false answer means "this run does
    // not need me" rather than "I failed".
    [[nodiscard]] virtual bool should_create() const { return true; }

    // Names of subsystems that must be initialised first. Unknown names are ignored, so a service can be
    // shared by hosts that do not provide every dependency.
    [[nodiscard]] virtual std::span<const std::string_view> dependencies() const { return {}; }

    // Returns false on failure; the collection reports the name and drops the instance.
    [[nodiscard]] virtual bool initialize() { return true; }
    virtual void shutdown() {}

private:
    friend class SubsystemCollection;
    bool created_ = false;
    bool initialized_ = false;
};

// Owns subsystems, creates them in dependency order and tears them down in reverse. Not a registry keyed by
// type id: with a handful of services an explicit list keeps creation order and error messages readable,
// and it makes "who owns this pointer" obvious.
class SubsystemCollection {
public:
    SubsystemCollection() = default;
    ~SubsystemCollection() { shutdown_all(); }
    SubsystemCollection(const SubsystemCollection&) = delete;
    SubsystemCollection& operator=(const SubsystemCollection&) = delete;

    // Adds a service. Returns false when it refuses creation (`should_create()`), when an instance with the
    // same name is already registered, or during the initialised state (a service cannot be added after the
    // collection has started, because later services may already depend on its absence).
    [[nodiscard]] bool add(std::unique_ptr<Subsystem> subsystem);

    // Initialises every registered service in dependency order. A service whose dependency failed is not
    // started. Returns the number of services that started; a zero count is not an error (nothing to do).
    [[nodiscard]] u32 initialize_all();

    // Reverse order, idempotent, safe to call twice (destructor does).
    void shutdown_all();

    [[nodiscard]] usize size() const { return entries_.size(); }
    [[nodiscard]] bool started() const { return started_; }
    [[nodiscard]] u32 initialized_count() const;

    // Borrowed lookups. Return null when absent, refused or failed; a caller that needs a service to exist
    // asserts on that rather than dereferencing a broken one.
    [[nodiscard]] Subsystem* find(std::string_view name);
    [[nodiscard]] const Subsystem* find(std::string_view name) const;

    template <typename T> [[nodiscard]] T* find_as(std::string_view name) {
        Subsystem* found = find(name);
        return found != nullptr ? dynamic_cast<T*>(found) : nullptr;
    }

private:
    struct Entry {
        std::unique_ptr<Subsystem> instance;
        bool initialized = false;
    };
    [[nodiscard]] bool dependencies_ready(const Subsystem& subsystem) const;
    [[nodiscard]] bool has_failed_dependency(std::string_view name) const;

    std::vector<Entry> entries_;
    // Names of services that did not start. The instances are gone, so the names are the only way a
    // dependant can learn that what it needs was dropped.
    std::vector<std::string> failed_names_;
    bool started_ = false;
};


// ==== attrval (merged into Subsystem.h) ====

// Attrval: an attribute value that is either stored directly or
// produced on demand by a bound getter — the UI/data-binding
// workhorse. Reading a bound attribute calls the getter every time
// (no caching); reading a stored one returns the stored value.
// set() unbinds any getter and stores a plain value. An attribute
// that was never set or bound reads as a default-constructed T
// (the engine version assumes a value was assigned; failing safe
// here keeps accidental reads defined).



namespace attrval {

template <typename T>
class Attribute {
public:
    using Getter = std::function<T()>;

    Attribute() = default;

    // Implicit construction from a plain value (stored, not bound).
    Attribute(const T& value) : value_(value), is_set_(true) {}
    Attribute(T&& value) : value_(std::move(value)), is_set_(true) {}

    // Binds a getter callable; every get() runs it.
    template <typename Callable>
        requires std::invocable<Callable&> && std::is_convertible_v<std::invoke_result_t<Callable&>, T>
    [[nodiscard]] static Attribute from_getter(Callable&& callable) {
        Attribute out;
        out.getter_ = Getter{[fn = std::forward<Callable>(callable)]() mutable {
            return static_cast<T>(fn());
        }};
        out.is_set_ = true;
        return out;
    }
    [[nodiscard]] static Attribute from_getter(Getter getter) {
        Attribute out;
        out.getter_ = std::move(getter);
        out.is_set_ = true;
        return out;
    }

    // (Re)binds a getter, discarding any stored value.
    template <typename Callable>
        requires std::invocable<Callable&> && std::is_convertible_v<std::invoke_result_t<Callable&>, T>
    void bind(Callable&& callable) {
        *this = from_getter(std::forward<Callable>(callable));
    }
    void bind(Getter getter) {
        getter_ = std::move(getter);
        is_set_ = true;
    }

    // Stores a plain value and unbinds any getter.
    void set(const T& value) {
        getter_ = nullptr;
        value_ = value;
        is_set_ = true;
    }
    void set(T&& value) {
        getter_ = nullptr;
        value_ = std::move(value);
        is_set_ = true;
    }
    Attribute& operator=(const T& value) {
        set(value);
        return *this;
    }
    Attribute& operator=(T&& value) {
        set(std::move(value));
        return *this;
    }

    void reset() {
        getter_ = nullptr;
        value_.reset();
        is_set_ = false;
    }

    // True when a value was assigned or a getter is bound.
    [[nodiscard]] bool is_set() const { return is_set_; }
    [[nodiscard]] bool is_bound() const { return static_cast<bool>(getter_); }

    // Current value: getter result when bound, stored value when
    // set, otherwise a default-constructed T.
    [[nodiscard]] T get() const {
        if (getter_) {
            return getter_();
        }
        if (value_.has_value()) {
            return *value_;
        }
        return T{};
    }
    operator T() const { return get(); }

private:
    std::optional<T> value_;
    Getter getter_;
    bool is_set_ = false;
};

} // namespace whale::attrval


// ==== crew (merged into Subsystem.h) ====

// Crew: a fixed-size thread pool that drains before it dies.
//
// submit() packages any callable into a std::future. wait_idle() blocks
// until the queue is empty and no worker is busy. The destructor (and
// shutdown()) drains queued work first, then joins — submitted tasks
// always run to completion unless the pool was stopped with
// shutdownNow(), which drops the queue (their futures break).
// submit() after shutdown returns a future that reports a broken promise.
//
// Worker count 0 means "hardware concurrency, clamped to [1, 8]".



namespace crew {

class Crew {
public:
    explicit Crew(usize worker_count = 0);
    ~Crew();

    Crew(const Crew&) = delete;
    Crew& operator=(const Crew&) = delete;

    template <typename Fn>
    [[nodiscard]] auto submit(Fn&& fn) -> std::future<std::decay_t<std::invoke_result_t<Fn>>> {
        using Return = std::decay_t<std::invoke_result_t<Fn>>;
        auto holder = std::make_unique<PackagedTask<Return>>(
            std::packaged_task<Return()>(std::forward<Fn>(fn)));
        std::future<Return> future = holder->task.get_future();
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (stopping_) {
                // `holder` is destroyed on return: the future breaks.
                return future;
            }
            queue_.push(std::move(holder));
        }
        work_available_.notify_one();
        return future;
    }

    // Blocks until no task is queued or running.
    void wait_idle();

    // Drains queued work, then stops workers. Idempotent.
    void shutdown();

    // Stops workers after the currently-running task; queued tasks are
    // dropped (their futures break). Idempotent.
    void shutdown_now();

    [[nodiscard]] usize worker_count() const { return workers_.size(); }
    [[nodiscard]] usize pending_count() {
        std::lock_guard<std::mutex> lock(mutex_);
        return queue_.size();
    }
    [[nodiscard]] usize active_count() {
        std::lock_guard<std::mutex> lock(mutex_);
        return active_;
    }
    [[nodiscard]] bool is_stopping() {
        std::lock_guard<std::mutex> lock(mutex_);
        return stopping_;
    }

private:
    struct TaskBase {
        virtual ~TaskBase() = default;
        virtual void run() = 0;
    };

    template <typename Return>
    struct PackagedTask final : TaskBase {
        explicit PackagedTask(std::packaged_task<Return()> value) : task(std::move(value)) {}
        void run() override { task(); }
        std::packaged_task<Return()> task;
    };

    void worker_loop();

    std::vector<std::thread> workers_;
    std::queue<std::unique_ptr<TaskBase>> queue_;
    mutable std::mutex mutex_;
    std::condition_variable work_available_;
    std::condition_variable idle_changed_;
    usize active_ = 0;
    bool stopping_ = false;
    bool drop_queued_ = false;
};

} // namespace whale::crew


// ==== order (merged into Subsystem.h) ====

// Order: topological ordering of a directed graph, deterministically.
//
// Nodes are small integer ids minted by add_node(). Edges point from a
// prerequisite to what it unblocks (add_edge(before, after)). sorted()
// runs Kahn's algorithm: repeatedly emit a node whose prerequisites are
// all emitted, always choosing the smallest index among the ready set, so
// the result is stable across runs and platforms. A cycle (including a
// self-loop) makes sorted() return nullopt rather than a partial order;
// has_cycle() answers the same question without producing the order.



namespace order {

class Dag {
public:
    using NodeId = u32;

    // Mints a node id (0-based, increasing).
    [[nodiscard]] NodeId add_node() {
        node_count_ += 1;
        return node_count_ - 1;
    }

    [[nodiscard]] usize node_count() const { return node_count_; }

    // Records that `from` must come before `to`. Out-of-range ids are
    // ignored (false). Duplicate edges are harmless.
    bool add_edge(NodeId from, NodeId to);

    [[nodiscard]] bool has_cycle() const { return !sorted().has_value(); }

    // Every node exactly once, prerequisites first; nullopt on a cycle.
    [[nodiscard]] std::optional<std::vector<NodeId>> sorted() const;

private:
    usize node_count_ = 0;
    std::vector<std::pair<NodeId, NodeId>> edges_;
};

} // namespace whale::order


// ==== route (merged into Subsystem.h) ====

// Route: shortest paths over a small weighted directed graph.
//
// Dijkstra's algorithm with a (distance, node id) priority order, so
// equal-cost choices resolve deterministically toward smaller node ids.
// Edge weights must be finite and >= 0 (zero is allowed); negative or
// non-finite weights are refused at insertion. shortest_path returns the
// total distance plus the full node path (both endpoints included), or
// nullopt when the target is unreachable (or an endpoint is invalid).
// from == to is the trivial zero-length path.



namespace route {

class Graph {
public:
    using NodeId = u32;

    struct Result {
        f64 distance = 0.0;
        std::vector<NodeId> path;
    };

    [[nodiscard]] NodeId add_node() {
        node_count_ += 1;
        return node_count_ - 1;
    }

    [[nodiscard]] usize node_count() const { return node_count_; }
    [[nodiscard]] usize edge_count() const { return edges_.size(); }

    // False for out-of-range ids or a negative/non-finite weight.
    bool add_edge(NodeId from, NodeId to, f64 weight);

    [[nodiscard]] std::optional<Result> shortest_path(NodeId from, NodeId to) const;

private:
    usize node_count_ = 0;
    std::vector<std::pair<std::pair<NodeId, NodeId>, f64>> edges_;
};

} // namespace whale::route


// ==== track (merged into Subsystem.h) ====

// Track: a 1D curve through authored (x, y) points, Catmull-Rom smoothed.
//
// This is the curve-editor shape behind grading curves and animation
// tracks: control points are sorted by x (evaluation sorts its own copy),
// the curve passes exactly through every point, and between points it
// follows cubic Hermite segments whose tangents are the non-uniform
// Catmull-Rom slopes (dy/dx from neighbouring points, one-sided at the
// ends) — so linear point data reproduces the line exactly, ends
// included. Duplicate x values collapse to the last point at that x.
// Input x clamps to the end points' range instead of extrapolating. An
// empty curve evaluates to the identity; a single point is a flat line
// at its y.
//
// apply_curve_image remaps every channel through the curve (the classic
// per-channel grading curve), saturating the result per channel.



namespace track {

struct Point {
    f32 x = 0.0f;
    f32 y = 0.0f;
};

// Curve value at `x`. Points are taken by value-span (any order).
[[nodiscard]] f32 eval_curve(std::span<const Point> points, f32 x);

// Per-channel curve remap over a row-major buffer. A size mismatch leaves
// the buffer untouched.
void apply_curve_image(std::vector<Vec3>& image, int width, int height,
                       std::span<const Point> curve);

} // namespace whale::track


// ==== trellis (merged into Subsystem.h) ====

// Trellis: a hierarchical, data-driven state machine runtime.
//
// A tree asset is a flat array of states (root at index 0, children referenced
// by index), a flat node vocabulary (tasks, conditions, evaluators, all
// immutable and shared across instances), and per-state transitions. The
// runtime orchestrates only: selection, the enter/tick/exit lifecycle, and the
// transition order. Behavior comes from consumer-supplied node objects.
//
// Contract (claim-free summary) is specified in docs/design/trellis-notes.md,
// the two-room reference reading this implementation was built from.



namespace trellis {

// One transition phase per tick is re-entrancy guarded; the transition loop
// re-plans at most this many times so event chains converge in one tick.
inline constexpr u32 kTransitionIterationBudget = 5;
// Tree depth bound: the active path is at most this long.
inline constexpr u32 kMaxActiveDepth = 16;
// A transition whose target is one of these completes the whole tree with the
// matching run status instead of changing state (the reference's completion
// handle, made explicit).
inline constexpr u32 kCompleteSucceeded = 0xFFFFFFFEu;
inline constexpr u32 kCompleteFailed = 0xFFFFFFFFu;

// ---------------------------------------------------------------------------
// Opt-in completion-transition decision fixes (default OFF)
//
// (StateTree completion

// Whale, not copied. Three mappings matter: the reference's `EnabledTasksNum` becomes a
// count of enabled tickable tasks WITH a usable instance-data slot at decision
// time; the reference's "pick the completion source from the bottom frame" becomes a
// deepest-active-state-first search; and the reference's debugger warning about scanning
// unnecessary parent frames becomes the `parent_scans_skipped` counter (Whale
// has no StateTree debugger). No shipped gameplay host opts in today — the
// Trellis test suite is the observable host. With the gate OFF the legacy
// decision path is byte-identical; there is no wire/ABI/asset-format change.
// ---------------------------------------------------------------------------

// Process-wide switch. Default OFF. Set before driving instances; it is read
// at each enter/decision site rather than captured per instance.
void set_completion_decision_fix_enabled(bool enabled);
[[nodiscard]] bool completion_decision_fix_enabled();

struct CompletionDecisionStats {
 // Matching completion transitions whose conditions were tested.
    u64 completion_transitions_evaluated = 0;
 // Ticks where no enabled tickable task existed and a terminal status was
 // synthesized instead of leaving the state Running.
    u64 terminal_no_task_decisions = 0;
 // Parent frames not scanned after a completion transition was found in a
 // deeper frame (the debugger-warning analogue).
    u64 parent_scans_skipped = 0;
};
[[nodiscard]] CompletionDecisionStats completion_decision_stats();

// One-shot observer, fired on the first terminal-no-task decision while the
// gate is ON. Reset clears the latch together with the counters and observer.
using CompletionDecisionObserver = void (*)();
void set_completion_decision_observer(CompletionDecisionObserver observer);
[[nodiscard]] bool completion_decision_observer_fired();
void reset_completion_decision_stats();

// Task status lattice with dominance: Failed > Succeeded > Stopped > Running.
enum class TaskStatus : u8 {
    Running = 0,
    Stopped = 1,
    Succeeded = 2,
    Failed = 3,
};

[[nodiscard]] inline bool status_is_terminal(TaskStatus status) {
    return status != TaskStatus::Running;
}

// Higher status wins; a Running result never masks a terminal one.
[[nodiscard]] inline TaskStatus merge_status(TaskStatus left, TaskStatus right) {
    return static_cast<TaskStatus>(max_value(static_cast<u32>(left), static_cast<u32>(right)));
}

// How a state decides it is finished: on the first non-Running task, or only
// once every task is non-Running.
enum class CompletionControl : u8 {
    Any = 0,
    All,
};

enum class TransitionTrigger : u8 {
    OnTick = 0,      // eligible every tick
    OnEvent,         // eligible when the given tag is queued
    OnStateCompleted, // owning state reached any terminal status
    OnStateSucceeded,
    OnStateFailed,
};

// Conflict rule: the first transition of the highest priority found wins.
enum class TransitionPriority : u8 {
    Low = 0,
    Normal,
    High,
};

enum class SelectionBehavior : u8 {
    TryEnterState = 0,
    TrySelectChildrenInOrder,
    TrySelectChildrenAtRandom,
    TrySelectChildrenWithHighestUtility,
    TryFollowTransitions,
    None, // never selected directly
};

// What a state does when selection fails at its children.
enum class SelectionFallback : u8 {
 // Nothing selected here: the caller tries the next selectable sibling.
    NextSelectableSibling = 0,
 // Nothing selected anywhere below: the selection of the parent fails.
    FailSelection,
};

// ---------------------------------------------------------------------------
// Nodes
// ---------------------------------------------------------------------------

// Per-instance mutable state base. Every task and evaluator owns one instance
// of `make_instance_data()` per running tree; node structs stay immutable.
struct NodeInstanceData {
    virtual ~NodeInstanceData() = default;
};

// Conditions run during state *selection*, before instance data exists, so
// they only see the caller's run context.
struct ConditionBase {
    virtual ~ConditionBase() = default;
    [[nodiscard]] virtual bool test(const void* run_context) const = 0;
};

struct TaskBase {
    virtual ~TaskBase() = default;

    [[nodiscard]] virtual std::unique_ptr<NodeInstanceData> make_instance_data() const {
        return std::make_unique<NodeInstanceData>();
    }
 // True when the tick loop should call tick() for this task.
    [[nodiscard]] virtual bool wants_tick() const { return true; }
 // Returns the initial status of the task: a task that finishes during
 // enter completes its state on the tick that entered it.
    [[nodiscard]] virtual TaskStatus enter(void* /*run_context*/, NodeInstanceData& /*data*/) const {
        return TaskStatus::Running;
    }
    [[nodiscard]] virtual TaskStatus tick(void* /*run_context*/, NodeInstanceData& /*data*/, f32 /*dt*/) const {
        return TaskStatus::Running;
    }
    virtual void exit(void* /*run_context*/, NodeInstanceData& /*data*/) const {}
 // End preemption only: occupying a task means its status stays terminal
 // until the state is left; the flag is an explicit opt-in.
    [[nodiscard]] virtual bool ends_preemption() const { return false; }
};

struct EvaluatorBase {
    virtual ~EvaluatorBase() = default;

    [[nodiscard]] virtual std::unique_ptr<NodeInstanceData> make_instance_data() const {
        return std::make_unique<NodeInstanceData>();
    }
    virtual void tree_start(void* /*run_context*/, NodeInstanceData& /*data*/) const {}
    virtual void tick(void* /*run_context*/, NodeInstanceData& /*data*/, f32 /*dt*/) const {}
    virtual void tree_stop(void* /*run_context*/, NodeInstanceData& /*data*/) const {}
};

// Utility hook for TrySelectChildrenWithHighestUtility. Returns a score; ties
// break by authored child order. Null means "no preference" (0 for all).
using UtilityScore = std::function<f32(const void* run_context)>;

// ---------------------------------------------------------------------------
// Asset
// ---------------------------------------------------------------------------

struct Transition {
    u32 target_state = 0;
    TransitionTrigger trigger = TransitionTrigger::OnTick;
 // Required tag for OnEvent transitions.
    u32 event_tag = 0;
    TransitionPriority priority = TransitionPriority::Normal;
 // Seconds before the transition fires once its conditions pass. Completion
 // triggers cannot delay.
    f32 delay = 0.0f;
    Array<const ConditionBase*> conditions;
    bool enabled = true;
};

struct State {
    Array<const TaskBase*> tasks;
    Array<const ConditionBase*> enter_conditions;
    Array<u32> children; // state indices, selection order = authored order
    Array<Transition> transitions;
    CompletionControl completion = CompletionControl::Any;
    SelectionBehavior behavior = SelectionBehavior::TryEnterState;
    SelectionFallback fallback = SelectionFallback::NextSelectableSibling;
    bool enabled = true;
 // Utility hook for TrySelectChildrenWithHighestUtility on the *parent*.
    UtilityScore utility;
};

struct TrellisAsset {
    Array<State> states; // root at index 0
    Array<const EvaluatorBase*> evaluators;

 // Structural validation: root exists, all child/target indices resolve,
 // every state has at least one task, and there are no state cycles.
    [[nodiscard]] bool validate() const;
};

// ---------------------------------------------------------------------------
// Runtime
// ---------------------------------------------------------------------------

enum class RunPhase : u8 {
    Idle = 0,
    Tick,
};

class TrellisInstance {
public:
    explicit TrellisInstance(const TrellisAsset& asset, u32 seed = 0);

    void start(void* run_context);
 // Immediate stop from outside a tick phase. Use request_stop() from a
 // node callback; it is deferred to the postlude of the open phase.
    void stop(void* run_context);
    void request_stop();

    void tick(void* run_context, f32 dt);

    void send_event(u32 tag);
 // Buffered forced transition: skips conditions and transition priority,
 // taken first on the next tick.
    void request_transition(u32 target_state);

    [[nodiscard]] RunPhase phase() const { return phase_; }
 // Running while active; Succeeded/Failed once a completion transition or a
 // stop ended the tree; Stopped after stop().
    [[nodiscard]] TaskStatus run_status() const { return run_status_; }
 // Active state path, root first. Empty when the tree is not running.
    [[nodiscard]] const Array<u32>& active_states() const { return active_; }
    [[nodiscard]] bool is_running() const { return run_status_ == TaskStatus::Running; }
 // Debug/tooling view: per-active-state status of the last tick.
    [[nodiscard]] const Array<TaskStatus>& state_status() const { return state_status_; }

private:
    struct DelayedTransition {
        u32 state_index = 0;
        u32 transition_index = 0;
        u32 event_tag = 0;
        f32 time_left = 0.0f;
    };

 // (state, task) -> a unique flat task index and its instance data slot.
    struct TaskSlot {
        u32 state_index = 0;
        u32 task_index = 0;
        const TaskBase* task = nullptr;
        std::unique_ptr<NodeInstanceData> data;
    };

    [[nodiscard]] const State& state_at(u32 index) const;
    [[nodiscard]] u32 task_slot_for(u32 state_index, u32 task_index) const;
    [[nodiscard]] TaskStatus enter_state(void* run_context, u32 state_index);
    void exit_state(void* run_context, u32 state_index);
    [[nodiscard]] TaskStatus tick_state(void* run_context, u32 state_index, f32 dt);
    void enter_evaluators(void* run_context);
    void tick_evaluators(void* run_context, f32 dt);
    void exit_evaluators(void* run_context);

    std::optional<Array<u32>> select_path(void* run_context, u32 from_state);
    [[nodiscard]] bool conditions_pass(const Transition& transition, const void* run_context) const;
    [[nodiscard]] bool event_present(u32 tag) const;
    void apply_transition(void* run_context, u32 target_state);
    bool trigger_transitions(void* run_context);
    bool try_completion_transitions(void* run_context);
    void arm_or_fire(void* run_context, u32 state_index, u32 transition_index, const Transition& transition);
    bool consume_event(u32 tag);
    void finish(void* run_context, TaskStatus status);
    [[nodiscard]] u32 next_random();

    const TrellisAsset& asset_;
    Array<u32> active_; // state indices, root first
    Array<TaskStatus> state_status_;
    Array<TaskSlot> task_slots_;
    Array<std::unique_ptr<NodeInstanceData>> evaluator_data_;
    Array<u32> forced_transitions_;
    Array<u32> event_queue_;
    Array<DelayedTransition> delayed_;
    RunPhase phase_ = RunPhase::Idle;
    TaskStatus run_status_ = TaskStatus::Running;
    TaskStatus last_tick_status_ = TaskStatus::Running;
    bool stop_requested_ = false;
    u32 seed_state_ = 0;
};

} // namespace whale::trellis


// ==== keystone (merged into Subsystem.h) ====

// Keystone: a registry of authored world slots (a "keystone definition" placed
// in the world) that gameplay code can find, reserve, occupy, and release.
//
// The registry describes, locates, and reserves slots; it never executes
// behavior. A claim is a priority-preemptive reservation; occupancy ends
// preemption; only teardown (or a later invalidation) clears an occupied slot.
// Single-threaded contract: all calls run on the caller's thread.
//
// Behavior contract (claim gate, tag policies, handle rules, budgets) is
// specified in docs/design/keystone-notes.md, which is the two-room reference
// reading this implementation was built from.



namespace keystone {

// A slot index of 0xFFFFFFFF is the "no slot" sentinel (handles, not data).
inline constexpr u32 kInvalidSlotIndex = 0xFFFFFFFFu;
inline constexpr u32 kInvalidUserId = 0;
inline constexpr u64 kInvalidObjectId = 0;

// Hard caps. Exceeding any of them is refused at registration with a logged
// error rather than silently truncated.
inline constexpr u32 kMaxSlotsPerObject = 255;
inline constexpr u32 kMaxObjects = 65536;
inline constexpr u32 kMaxEnableReasons = 16;
inline constexpr u32 kMaxTagQueryTerms = 64;
inline constexpr u32 kMaxBehaviorKeys = 64;

// Broad-phase defaults. One uniform grid over XZ; the cell size only trades
// candidate count for per-cell cost, never query semantics.
inline constexpr f32 kGridCellSize = 8.0f;

// Query output bound. `find` never returns more than this many results.
inline constexpr u32 kMaxQueryResults = 4096;

// Ordered claim priority. None is the hidden minimum and can never preempt.
enum class ClaimPriority : u8 {
    None = 0,
    Low,
    BelowNormal,
    Normal,
    AboveNormal,
    High,
};

// Runtime state of one slot. Disabled is orthogonal state (see below).
enum class SlotState : u8 {
    Free = 0,   // slot is available
    Claimed,    // reserved, interaction not active
    Occupied,   // claimed and active
};

// Object-level disable reasons share one 16-bit mask; the enum occupies the
// low bits, and the cap below is enforced on every toggle.
enum class EnableReason : u16 {
    Gameplay = 1u << 0,
    Scripting = 1u << 1,
    Streaming = 1u << 2,
    Debug = 1u << 3,
};

// A required/excluded tag filter. An empty query is permissive and matches
// everything (never filters).
struct TagQuery {
    Array<std::string> require_all;
    Array<std::string> exclude_any;

    [[nodiscard]] bool is_empty() const {
        return require_all.empty() && exclude_any.empty();
    }
};

// How object and slot activity tags combine for a request.
enum class TagMergePolicy : u8 {
    Combine = 0,  // union of object and slot tags
    Override,     // slot tags replace object tags only when the slot has any
};

// How object and slot user-tag queries are applied to a request's user tags.
enum class TagFilterPolicy : u8 {
    NoFilter = 0,  // user-tag queries are ignored entirely
    Combine,       // both the object and the slot query must pass
    Override,      // the slot query, when non-empty; otherwise the object query
};

// A sorted, deduplicated tag list.
using TagSet = Array<std::string>;

// One authored slot: an offset from the object position, its tags, its
// user-tag query, the behavior keys it can hand off, and its initial enable.
struct SlotDefinition {
    Vec3 offset{};
    TagSet tags;
    TagQuery user_query;
    Array<std::string> behavior_keys;
    bool enabled = true;
};

// A shareable place definition. `bounds_extent` is the object's broad-phase
// footprint around its position.
struct Definition {
    Array<SlotDefinition> slots;
    TagSet tags;
    TagQuery user_query;
    TagMergePolicy merge_policy = TagMergePolicy::Override;
    TagFilterPolicy filter_policy = TagFilterPolicy::Override;
    Vec3 bounds_extent{1.0f, 1.0f, 1.0f};

    [[nodiscard]] bool is_valid() const;
};

// Opaque object identity: a monotonic id minted by the registry.
using ObjectId = u64;

// (object id, slot index). The slot index is 0-based and below the
// definition's slot count.
struct SlotHandle {
    ObjectId object = kInvalidObjectId;
    u32 slot_index = kInvalidSlotIndex;

    [[nodiscard]] bool is_valid() const {
        return object != kInvalidObjectId && slot_index != kInvalidSlotIndex;
    }

    [[nodiscard]] bool operator==(const SlotHandle& other) const {
        return object == other.object && slot_index == other.slot_index;
    }
    [[nodiscard]] bool operator!=(const SlotHandle& other) const {
        return !(*this == other);
    }
};

// (object id, slot index, user id). The user id is minted by a successful
// claim, never reused, and is the only release token that works.
struct ClaimHandle {
    ObjectId object = kInvalidObjectId;
    u32 slot_index = kInvalidSlotIndex;
    u32 user = kInvalidUserId;

    [[nodiscard]] bool is_valid() const {
        return object != kInvalidObjectId && slot_index != kInvalidSlotIndex &&
               user != kInvalidUserId;
    }

    [[nodiscard]] bool operator==(const ClaimHandle& other) const {
        return object == other.object && slot_index == other.slot_index && user == other.user;
    }
    [[nodiscard]] bool operator!=(const ClaimHandle& other) const {
        return !(*this == other);
    }
};

// Fired before an aborted slot is reset to Free, with the slot's state at the
// moment of the abort (Claimed or Occupied) and the handle that held it.
using InvalidatedCallback = std::function<void(const ClaimHandle& handle, SlotState previous_state)>;

// A find request. `user_tags` are the requester's tags; `activity_requirements`
// filter the effective activity tags; `claim_priority` gates preemption (only
// slots claimed at a strictly lower priority are eligible), which also doubles
// as "include claimed slots".
struct SlotQuery {
    TagQuery activity_requirements;
    TagSet user_tags;
    Array<std::string> behavior_keys;
    ClaimPriority claim_priority = ClaimPriority::Normal;
};

class KeystoneRegistry {
public:
    KeystoneRegistry() = default;

    // Registration is a snapshot of `position`; see update_position().
    // Returns kInvalidObjectId with a logged error when the definition is
    // invalid (no enabled slots, non-finite geometry, over budget) or when the
    // registry is full.
    [[nodiscard]] ObjectId register_object(const Definition& definition, const Vec3& position);
    bool unregister_object(ObjectId id);
    // The resetting form of the removal above: the object goes away AND the caller's
    // handle variable is set to kInvalidObjectId, so the value that named the entry
    // can no longer be mistaken for a live one.
    //

    // the "no index" sentinel, " now
    // resets the handle to INDEX_NONE, matching the other spatial partition
    // structures"): two of the four structures already did this, and the one that did
    // not is what left "callers ... [unable] to tell a removed handle from a live

    //
    // A refused removal (the handle named no live object) leaves the caller's value
    // alone rather than clearing state it may still need; the reset is only what a
    // removal actually performed.
    //
    // This is a separate name rather than an overload on `ObjectId&`: an lvalue
    // argument would then resolve to the resetting form silently, changing the
    // behaviour of every existing caller that passes a variable.
    bool unregister_object_and_reset(ObjectId& id);
    [[nodiscard]] bool is_object_valid(ObjectId id) const;
    [[nodiscard]] u32 object_count() const;

    // Re-inserts the object under the recomputed bounds. Never aborts a claim.
    bool update_position(ObjectId id, const Vec3& position);

    // Enable/disable never cancels an in-flight claim; it only removes the
    // object (and its slots) from future queries.
    bool set_object_enabled(ObjectId id, bool enabled);
    bool set_object_enabled_for_reason(ObjectId id, EnableReason reason, bool enabled);
    [[nodiscard]] bool is_object_enabled(ObjectId id) const;
    [[nodiscard]] bool is_enabled_for_reason(ObjectId id, EnableReason reason) const;
    // Returns the previous combined enable state; false only for invalid handles.
    bool set_slot_enabled(const SlotHandle& handle, bool enabled);

    // Claim gate: enabled AND (Free OR Claimed at a strictly lower priority).
    [[nodiscard]] bool can_be_claimed(const SlotHandle& handle, ClaimPriority priority) const;
    // Preemptive reservation. Aborts the previous claim (firing its invalidation
    // callback with the pre-release state) when the priority is strictly higher.
    [[nodiscard]] ClaimHandle claim(const SlotHandle& handle, ClaimPriority priority);
    // Ends preemption. Returns false for a foreign/expired handle.
    bool occupy(const ClaimHandle& handle);
    // Owner-bound release. A state or user mismatch is a hard error that
    // changes nothing.
    bool release(const ClaimHandle& handle);

    [[nodiscard]] std::optional<SlotState> slot_state(const SlotHandle& handle) const;
    [[nodiscard]] bool is_claim_valid(const ClaimHandle& handle) const;
    [[nodiscard]] Vec3 slot_position(const SlotHandle& handle) const;

    // Installs the invalidation callback for an outstanding claim. A slot
    // invalidated later (preemption or teardown) calls it once, then forgets it.
    bool install_invalidation_callback(const ClaimHandle& handle, InvalidatedCallback callback);

    // Runtime instance tags, evaluated exactly like authored object tags.
    bool add_tag(ObjectId id, std::string_view tag);
    bool remove_tag(ObjectId id, std::string_view tag);

    // Queries. Results are sorted by (object id, slot index) and bounded by
    // kMaxQueryResults. `find` requires a valid box (an invalid box is a logged
    // error and returns nothing); `find_all` scans every object in id order.
    [[nodiscard]] Array<SlotHandle> find(const AABB& box, const SlotQuery& filter) const;
    [[nodiscard]] Array<SlotHandle> find_all(const SlotQuery& filter) const;
    [[nodiscard]] Array<SlotHandle> find_slots(ObjectId id, const SlotQuery& filter) const;

private:
    struct RuntimeSlot {
        SlotState state = SlotState::Free;
        u32 user = kInvalidUserId;
        ClaimPriority claimed_priority = ClaimPriority::None;
        bool slot_enabled = true;
        InvalidatedCallback on_invalidated;
    };

    struct Runtime {
        Vec3 position{};
        TagSet instance_tags;
        u16 disable_reasons = 0;
        Array<RuntimeSlot> slots;
    };

    struct CellKey {
        i32 x = 0;
        i32 z = 0;

        [[nodiscard]] bool operator==(const CellKey& other) const {
            return x == other.x && z == other.z;
        }
    };

    struct CellKeyHash {
        [[nodiscard]] usize operator()(const CellKey& key) const {
            return static_cast<usize>(key.x) * 73856093u ^ static_cast<usize>(key.z) * 19349663u;
        }
    };

    struct QueryOutput {
        Array<SlotHandle> result;
        bool truncated = false;
    };

    [[nodiscard]] const Runtime* find_runtime(ObjectId id) const;
    [[nodiscard]] Runtime* find_runtime(ObjectId id);
    [[nodiscard]] bool slot_matches(ObjectId id, const Runtime& runtime, u32 slot_index,
                                    const SlotQuery& filter) const;
    void append_matching_slots(ObjectId id, QueryOutput& output, const SlotQuery& filter) const;
    void collect_grid_candidates(const AABB& box, Array<ObjectId>& ids) const;
    void grid_insert(ObjectId id, const AABB& bounds);
    void grid_remove(ObjectId id, const AABB& bounds);
    void abort_slot(ObjectId id, u32 slot_index, Runtime& runtime);

    Array<Definition> definitions_;
    HashMap<ObjectId, Runtime> runtimes_;
    // Object ids in ascending order (ids only ever increase), used so find_all
    // does not depend on the hash map's iteration order.
    Array<ObjectId> order_;
    HashMap<CellKey, Array<ObjectId>, CellKeyHash> cells_;
    u32 next_user_ = 1;
};

} // namespace whale::keystone


// ==== signal (merged into Subsystem.h) ====

// Signal: a synchronous multicast event with scoped connections.
//
// connect() stores a callback and returns a Connection token; the token
// disconnects on destruction (move-only, like a scope guard), so a
// subscriber's lifetime is its subscription. emit() walks a snapshot of
// the slot list in subscription order: slots connected during an emit
// wait for the next one, and a slot disconnected mid-emit (by an earlier
// callback) is skipped. disconnect() on a token is explicit and
// idempotent through release().
//
// Single-threaded contract, like the rest of the engine's core seams.



namespace signal {

template <typename... Args>
class Signal {
public:
    using Callback = std::function<void(Args...)>;

    // RAII subscription handle. Destroying it disconnects. Move-only;
    // release() detaches without disconnecting.
    class Connection {
    public:
        Connection() = default;
        Connection(Signal* owner, u32 id) : owner_(owner), id_(id) {}

        Connection(const Connection&) = delete;
        Connection& operator=(const Connection&) = delete;

        Connection(Connection&& other) noexcept : owner_(other.owner_), id_(other.id_) {
            other.owner_ = nullptr;
            other.id_ = 0;
        }
        Connection& operator=(Connection&& other) noexcept {
            if (this != &other) {
                reset();
                owner_ = other.owner_;
                id_ = other.id_;
                other.owner_ = nullptr;
                other.id_ = 0;
            }
            return *this;
        }

        ~Connection() { reset(); }

        // Disconnects now (idempotent). Afterwards this token is empty.
        void reset() {
            if (owner_ != nullptr) {
                owner_->disconnect_id(id_);
                owner_ = nullptr;
                id_ = 0;
            }
        }

        // Detaches without disconnecting: the slot stays subscribed and
        // the caller takes responsibility for disconnect_id bookkeeping
        // via this token's former id (returned).
        [[nodiscard]] u32 release() {
            const u32 id = id_;
            owner_ = nullptr;
            id_ = 0;
            return id;
        }

        [[nodiscard]] bool connected() const { return owner_ != nullptr; }
        [[nodiscard]] u32 id() const { return id_; }

    private:
        Signal* owner_ = nullptr;
        u32 id_ = 0;
    };

    Signal() = default;
    Signal(const Signal&) = delete;
    Signal& operator=(const Signal&) = delete;

    // Subscribes `callback`; the returned token owns the subscription.
    // An empty callback yields an empty token.
    [[nodiscard]] Connection connect(Callback callback) {
        if (!callback) {
            return Connection{};
        }
        const u32 id = next_id_++;
        slots_.push_back(Slot{id, std::move(callback)});
        return Connection{this, id};
    }

    // Disconnects by id. False when no such slot (already gone).
    bool disconnect_id(u32 id) {
        for (usize i = 0; i < slots_.size(); ++i) {
            if (slots_[i].id == id) {
                slots_.erase(slots_.begin() + static_cast<std::ptrdiff_t>(i));
                return true;
            }
        }
        return false;
    }

    void clear() { slots_.clear(); }

    [[nodiscard]] usize size() const { return slots_.size(); }
    [[nodiscard]] bool empty() const { return slots_.empty(); }

    // Calls every still-connected slot from the snapshot taken here, in
    // subscription order. Returns how many callbacks ran.
    usize emit(Args... args) {
        const std::vector<Slot> snapshot = slots_;
        usize ran = 0;
        for (const Slot& slot : snapshot) {
            if (!contains(slot.id)) {
                continue; // Disconnected mid-emit by an earlier callback.
            }
            slot.callback(args...);
            ++ran;
        }
        return ran;
    }

private:
    struct Slot {
        u32 id = 0;
        Callback callback;
    };

    [[nodiscard]] bool contains(u32 id) const {
        for (const Slot& slot : slots_) {
            if (slot.id == id) {
                return true;
            }
        }
        return false;
    }

    std::vector<Slot> slots_;
    u32 next_id_ = 1;
};

} // namespace whale::signal


// ==== scope (merged into Subsystem.h) ====

// Scope: run cleanup when a scope ends — including exception unwinding.
//
//   auto guard = make_scope_guard([&] { file.close(); });
//
// The guard fires on destruction unless dismissed (release() disarms it
// and hands back the callable's ownership token). Guards are move-only:
// moving transfers the obligation, so exactly one guard ever fires.
// Nested guards fire innermost-first (ordinary RAII destruction order).



namespace scope {

template <typename F>
class ScopeGuard {
public:
    explicit ScopeGuard(F&& fn) : fn_(std::move(fn)), active_(true) {}

    ScopeGuard(const ScopeGuard&) = delete;
    ScopeGuard& operator=(const ScopeGuard&) = delete;

    ScopeGuard(ScopeGuard&& other) noexcept(std::is_nothrow_move_constructible_v<F>)
        : fn_(std::move(other.fn_)), active_(other.active_) {
        other.active_ = false;
    }

    ScopeGuard& operator=(ScopeGuard&& other) noexcept(std::is_nothrow_move_assignable_v<F>) {
        if (this != &other) {
            execute_if_active();
            fn_ = std::move(other.fn_);
            active_ = other.active_;
            other.active_ = false;
        }
        return *this;
    }

    ~ScopeGuard() { execute_if_active(); }

    // Disarms without running. Returns whether it had been armed.
    bool dismiss() {
        const bool was_active = active_;
        active_ = false;
        return was_active;
    }

    // Disarms and returns the stored callable (ownership hand-back).
    F release() {
        active_ = false;
        return std::move(fn_);
    }

    [[nodiscard]] bool active() const { return active_; }

private:
    void execute_if_active() {
        if (active_) {
            active_ = false;
            fn_();
        }
    }

    F fn_;
    bool active_ = false;
};

template <typename F>
[[nodiscard]] ScopeGuard<std::decay_t<F>> make_scope_guard(F&& fn) {
    using Decayed = std::decay_t<F>;
    return ScopeGuard<Decayed>(Decayed(std::forward<F>(fn)));
}

} // namespace whale::scope


// ==== notnull (merged into Subsystem.h) ====

// Notnull: a wrapper that records "this pointer-like value is never
// null". Construction from a null value fails fast (abort), so the
// check happens exactly once where the value enters the system;
// afterwards access is unchecked and the compiler may assume the
// invariant. There is deliberately no default construction and no
// construction/comparison against nullptr (those overloads are
// deleted). try_from() is the non-aborting alternative factory
// returning nullopt for null input.



namespace notnull {

namespace detail {

[[noreturn]] inline void report_null() {
    std::abort();
}

// Null test that works for raw pointers and pointer-like wrappers
// (unique_ptr and friends) via comparison with nullptr.
template <typename T>
[[nodiscard]] bool is_null(const T& value) noexcept {
    return value == nullptr;
}

} // namespace detail

template <typename T>
class NotNull {
    static_assert(!std::is_same_v<T, std::nullptr_t>, "NotNull cannot wrap nullptr_t");

public:
    using element_type = std::remove_cv_t<std::remove_pointer_t<T>>;

    NotNull() = delete;
    NotNull(std::nullptr_t) = delete;

    explicit NotNull(const T& value) : value_(value) {
        if (detail::is_null(value_)) {
            detail::report_null();
        }
    }
    explicit NotNull(T&& value) : value_(std::move(value)) {
        if (detail::is_null(value_)) {
            detail::report_null();
        }
    }

    // Non-aborting factory.
    [[nodiscard]] static std::optional<NotNull> try_from(const T& value) {
        if (detail::is_null(value)) {
            return std::nullopt;
        }
        return NotNull{value};
    }
    [[nodiscard]] static std::optional<NotNull> try_from(T&& value) {
        if (detail::is_null(value)) {
            return std::nullopt;
        }
        return NotNull{std::move(value)};
    }

    NotNull(const NotNull&) = default;
    NotNull(NotNull&&) = default;
    NotNull& operator=(const NotNull&) = default;
    NotNull& operator=(NotNull&&) = default;

    NotNull& operator=(std::nullptr_t) = delete;

    [[nodiscard]] T& get() noexcept { return value_; }
    [[nodiscard]] const T& get() const noexcept { return value_; }

    operator T() const noexcept { return value_; }

    [[nodiscard]] const T& operator->() const noexcept { return value_; }
    decltype(auto) operator*() const noexcept { return *value_; }

    friend bool operator==(const NotNull& a, const NotNull& b) { return a.value_ == b.value_; }
    friend bool operator!=(const NotNull& a, const NotNull& b) { return !(a == b); }

    friend bool operator==(const NotNull&, std::nullptr_t) = delete;
    friend bool operator!=(const NotNull&, std::nullptr_t) = delete;
    friend bool operator==(std::nullptr_t, const NotNull&) = delete;
    friend bool operator!=(std::nullptr_t, const NotNull&) = delete;

private:
    T value_;
};

template <typename T>
NotNull(T) -> NotNull<T>;

} // namespace whale::notnull


// ==== uid (merged into Subsystem.h) ====

// Uid: 128-bit identifiers stored as four u32 components. The all-zero
// value is the invalid id (that is how "no id" is represented).
// Ordering is lexicographic by component. Text forms are the familiar
// hex layouts (plain digits, hyphenated 8-4-4-4-12, braced, and the
// 8-8-8-8 component form); parse() accepts all of them case-
// insensitively and rejects anything else. Bytes are big-endian
// (component a first, most-significant byte first).



namespace uid {

enum class Format {
    Digits,                  // 32 uppercase hex digits
    DigitsLower,             // 32 lowercase hex digits
    DigitsWithHyphens,       // 8-4-4-4-12, uppercase
    DigitsWithHyphensLower,  // 8-4-4-4-12, lowercase
    DigitsWithHyphensInBraces,
    DigitsWithHyphensInParentheses,
    HexValuesInBraces,       // {0x........,0x....,0x....,{0x..,..}}
    UniqueObjectGuid,        // AAAA-BBBB-CCCC-DDDD (8 hex each)
};

struct Uid {
    u32 a = 0;
    u32 b = 0;
    u32 c = 0;
    u32 d = 0;

    [[nodiscard]] constexpr bool is_valid() const noexcept {
        return (a | b | c | d) != 0u;
    }
    void invalidate() noexcept { a = b = c = d = 0u; }

    // Component by index; the index wraps modulo 4.
    [[nodiscard]] constexpr u32 operator[](int index) const noexcept {
        const u32 tables[4] = {a, b, c, d};
        return tables[static_cast<u32>(index) & 3u];
    }
    [[nodiscard]] constexpr u32& operator[](int index) noexcept {
        u32* slots[4] = {&a, &b, &c, &d};
        return *slots[static_cast<u32>(index) & 3u];
    }

    [[nodiscard]] std::string to_string(Format format = Format::DigitsWithHyphensLower) const;
    // Parses any format to_string can produce except HexValuesInBraces.
    [[nodiscard]] static std::optional<Uid> parse(std::string_view text);

    [[nodiscard]] constexpr std::array<u8, 16> to_bytes() const noexcept {
        std::array<u8, 16> out{};
        const u32 words[4] = {a, b, c, d};
        for (usize i = 0; i < 4; ++i) {
            out[i * 4 + 0] = static_cast<u8>(words[i] >> 24u);
            out[i * 4 + 1] = static_cast<u8>(words[i] >> 16u);
            out[i * 4 + 2] = static_cast<u8>(words[i] >> 8u);
            out[i * 4 + 3] = static_cast<u8>(words[i]);
        }
        return out;
    }
    [[nodiscard]] static std::optional<Uid> from_bytes(std::span<const u8> bytes);

    // Deterministic hash (FNV-1a over the big-endian bytes).
    [[nodiscard]] u64 hash() const noexcept;

    // Seeded generation (plain random components; never invalid).
    [[nodiscard]] static Uid make_seeded(DeterministicRng& rng);
    // Fresh generation from std::random_device entropy (never invalid).
    [[nodiscard]] static Uid make_fresh();

    friend constexpr bool operator==(const Uid& x, const Uid& y) noexcept {
        return x.a == y.a && x.b == y.b && x.c == y.c && x.d == y.d;
    }
    friend constexpr bool operator!=(const Uid& x, const Uid& y) noexcept { return !(x == y); }
    friend constexpr bool operator<(const Uid& x, const Uid& y) noexcept {
        if (x.a != y.a) {
            return x.a < y.a;
        }
        if (x.b != y.b) {
            return x.b < y.b;
        }
        if (x.c != y.c) {
            return x.c < y.c;
        }
        return x.d < y.d;
    }
    friend constexpr bool operator>(const Uid& x, const Uid& y) noexcept { return y < x; }
    friend constexpr bool operator<=(const Uid& x, const Uid& y) noexcept { return !(y < x); }
    friend constexpr bool operator>=(const Uid& x, const Uid& y) noexcept { return !(x < y); }
};

} // namespace uid

} // namespace whale

namespace std {
template <>
struct hash<whale::uid::Uid> {
    [[nodiscard]] size_t operator()(const whale::uid::Uid& id) const noexcept {
        return static_cast<size_t>(id.hash());
    }
};
} // namespace std

namespace whale {


// ==== unionfind (merged into Subsystem.h) ====

// UnionFind: disjoint-set union (same mathematical object as the sized
// disjoint sets geometry code uses for mesh component labelling).
//
//  - find() returns the set representative and collapses the path it
//    walked (path halving) so repeated lookups stay near-constant.
//  - find_root() is the const twin: same representative, no collapsing.
//  - unite() links by size (smaller tree under larger) and reports
//    whether a merge happened; component_size() reads the size stored
//    at the root.
//  - groups() compacts the partition into member lists: scanned in id
//    order, groups appear by first member, members ascending, groups
//    smaller than `min_size` dropped entirely.
//
// Invalid ids (out of range) answer kInvalid from find* and false/0
// from the predicates — they never alias a real set.



namespace unionfind {

class DisjointSet {
public:
    using Id = u32;
    inline static constexpr Id kInvalid = 0xFFFFFFFFu;

    explicit DisjointSet(usize count = 0) { init(count); }

    void init(usize count);
    [[nodiscard]] Id add_node();

    [[nodiscard]] usize size() const { return parents_.size(); }
    [[nodiscard]] usize set_count() const { return set_count_; }

    // Representative with path halving; kInvalid when out of range.
    [[nodiscard]] Id find(Id id);
    // Representative without modifying the tree; kInvalid out of range.
    [[nodiscard]] Id find_root(Id id) const;

    // Merges two sets by size. False when already together or invalid.
    bool unite(Id a, Id b);

    [[nodiscard]] bool connected(Id a, Id b) const;
    // Members in id's set; 0 when invalid.
    [[nodiscard]] usize component_size(Id id) const;

    // Compact groups (see header comment): members ascending, groups in
    // first-member order, groups below `min_size` omitted.
    [[nodiscard]] std::vector<std::vector<Id>> groups(usize min_size = 1) const;

private:
    std::vector<Id> parents_;
    std::vector<u32> sizes_;
    usize set_count_ = 0;
};

} // namespace whale::unionfind


// ==== mixer (merged into Subsystem.h) ====

// Mixer: the channel mixer, Photoshop's favourite blunt instrument.
//
// A row-major 3x3 matrix remaps channels by source contribution:
//   out_i = saturate(sum_j M[i*3+j] * in_j)
// Identity keeps the colour; a permutation swaps channels; rows above
// 1.0 in sum overshoot into clamp (the channel-mixer "bleed" look).
// monochrome collapses to a weighted grey replicated on all channels;
// weights are the caller's (Rec.709 luma is (0.2126, 0.7152, 0.0722),
// a red-filter infrared look is (1.0, 0.0, 0.0), and so on).
// Non-finite matrix entries and channels read as zero.



namespace mixer {

using Matrix3 = std::array<f32, 9>;

// Channel-mixed colour, clamped to [0, 1] per channel.
[[nodiscard]] Vec3 apply_matrix(const Vec3& color, const Matrix3& matrix);

// Weighted monochrome: grey = dot(weights, colour), replicated.
[[nodiscard]] Vec3 monochrome(const Vec3& color, const Vec3& weights);

// Whole-buffer passes. Size mismatches leave the buffer untouched.
void apply_channel_mixer(std::vector<Vec3>& image, int width, int height, const Matrix3& matrix);
void apply_monochrome(std::vector<Vec3>& image, int width, int height, const Vec3& weights);

} // namespace whale::mixer


} // namespace whale
