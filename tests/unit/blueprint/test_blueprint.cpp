#include "whale/blueprint/Compiler.h"
#include "whale/blueprint/Debugger.h"
#include "whale/blueprint/Graph.h"
#include "whale/blueprint/GraphIO.h"
#include "whale/blueprint/Runtime.h"
#include "whale/blueprint/VM.h"
#include "whale/core/Log.h"
#include "test_framework.h"
#include "test_paths.h"

#include <limits>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

using namespace whale;
using namespace whale::blueprint;

namespace {

Node* find_node(Graph& graph, NodeKind kind, f32 min_x = -1.0e9f) {
    for (Node& node : graph.nodes) {
        if (node.kind == kind && node.x >= min_x) {
            return &node;
        }
    }
    return nullptr;
}

struct DoorCounters {
    int open = 0;
    int closed = 0;
    f64 last_delta = 0.0;
};

void register_door_natives(NativeLibrary& library, DoorCounters* counters) {
    library.add("door.open", {ValueType::Float}, ValueType::None, false,
                [counters](const Value* args, u32 count) {
                    if (counters != nullptr) {
                        ++counters->open;
                        counters->last_delta = count > 0 ? args[0].as_float() : 0.0;
                    }
                    return Value::none();
                });
    library.add("door.closed", {}, ValueType::None, false,
                [counters](const Value*, u32) {
                    if (counters != nullptr) {
                        ++counters->closed;
                    }
                    return Value::none();
                });
}

struct DemoRun {
    std::vector<Value> variables;
    u32 instructions = 0;
    int open = 0;
    int closed = 0;
};

DemoRun run_demo_ticks(u32 ticks) {
    DemoRun run;
    Runtime runtime;
    DoorCounters counters;
    register_door_natives(runtime.natives(), &counters);
    const u64 asset = runtime.add_asset("BP_Demo", build_demo_door_graph());
    const InstanceId instance = runtime.spawn(asset);
    (void)runtime.begin_play();
    for (u32 index = 0; index < ticks; ++index) {
        const RunReport report = runtime.tick(1.0f / 60.0f);
        run.instructions += report.instructions;
    }
    const BlueprintInstance* found = runtime.find_instance(instance);
    run.variables = found != nullptr ? found->vm.variable_values() : std::vector<Value>{};
    run.open = counters.open;
    run.closed = counters.closed;
    return run;
}

Graph build_function_graph() {
    Graph graph;
    graph.kind = GraphKind::Function;
    graph.name = "F_AddOne";
    graph.id = graph.allocate_guid();
    Node& entry = add_function_entry(graph, "AddOne", 30.0f, 40.0f);
    add_pin(graph, entry, "Value", PinType::Int, PinDirection::Output, Literal::of_int(0), true);
    Node& one = add_literal(graph, Literal::of_int(1), 30.0f, 200.0f);
    Node& add = add_arithmetic(graph, ArithmeticOp::Add, PinType::Int, 280.0f, 120.0f);
    Node& result = add_function_result(graph, PinType::Int, 520.0f, 40.0f);
    const Pin* value = node_pin(entry, "Value", PinDirection::Output);
    const Pin* literal = node_pin(one, "value", PinDirection::Output);
    const Pin* a = node_pin(add, "a", PinDirection::Input);
    const Pin* b = node_pin(add, "b", PinDirection::Input);
    const Pin* sum = node_pin(add, "result", PinDirection::Output);
    const Pin* ret = node_pin(result, "return", PinDirection::Input);
    const Pin* then = node_pin(entry, "then", PinDirection::Output);
    const Pin* exec = node_pin(result, "exec", PinDirection::Input);
    CHECK(graph.connect(value->id, a->id));
    CHECK(graph.connect(literal->id, b->id));
    CHECK(graph.connect(sum->id, ret->id));
    CHECK(graph.connect(then->id, exec->id));
    return graph;
}

// Builds "BeginPlay -> Set Gold = <arithmetic op>(left, right)" and runs it once.
RunReport run_int_arithmetic(ArithmeticOp op, i64 left_value, i64 right_value, Value* out_value) {
    Graph graph;
    graph.kind = GraphKind::Event;
    graph.name = "BP_IntArith";
    graph.id = graph.allocate_guid();
    Node& event = add_event_node(graph, EventKind::BeginPlay, "BeginPlay", 0.0f, 0.0f);
    Variable& gold = add_variable(graph, "Gold", ValueType::Int);
    Node& setter = add_variable_set(graph, gold.id, 200.0f, 0.0f);
    Node& left = add_literal(graph, Literal::of_int(left_value), 0.0f, 200.0f);
    Node& right = add_literal(graph, Literal::of_int(right_value), 0.0f, 300.0f);
    Node& arithmetic = add_arithmetic(graph, op, PinType::Int, 200.0f, 250.0f);
    CHECK(graph.connect(node_pin(event, "then", PinDirection::Output)->id,
                        node_pin(setter, "exec", PinDirection::Input)->id));
    CHECK(graph.connect(node_pin(left, "value", PinDirection::Output)->id,
                        node_pin(arithmetic, "a", PinDirection::Input)->id));
    CHECK(graph.connect(node_pin(right, "value", PinDirection::Output)->id,
                        node_pin(arithmetic, "b", PinDirection::Input)->id));
    CHECK(graph.connect(node_pin(arithmetic, "result", PinDirection::Output)->id,
                        node_pin(setter, "value", PinDirection::Input)->id));

    Runtime runtime;
    const u64 asset = runtime.add_asset("BP_IntArith", graph);
    const InstanceId instance = runtime.spawn(asset);
    RunReport report = runtime.begin_play();
    const BlueprintInstance* found = runtime.find_instance(instance);
    if (out_value != nullptr && found != nullptr && !found->vm.variable_values().empty()) {
        *out_value = found->vm.variable_values()[0];
    }
    return report;
}

// One-instruction BeginPlay program parked at pc 0 on node 4242, for driving
// Debugger::handle() directly without a Runtime.
VM make_debugger_probe_vm() {
    auto program = std::make_shared<Program>();
    program->name = "debugger_probe";
    program->max_registers = 2;
    program->node_guids.push_back(4242);
    Chunk chunk;
    chunk.name = "begin_play";
    chunk.is_event = true;
    chunk.event_kind = EventKind::BeginPlay;
    chunk.begin = 0;
    chunk.end = 1;
    chunk.max_registers = 2;
    program->chunks.push_back(chunk);
    Instruction nop;
    nop.opcode = Op::Nop;
    program->code.push_back(nop);
    program->code_nodes.push_back(0);
    VM vm(7);
    vm.bind(program, nullptr);
    CHECK(vm.begin_event(EventKind::BeginPlay, "", nullptr, 0));
    return vm;
}

// Five-chunk frame probe for VM::begin_function/current_chunk/clear_frames:
//   0 begin_play      event [0,1)  Nop
//   1 sum_args        fn    [1,3)  Add r2, r0, r1; Return r2  (2 params)
//   2 return_second   fn    [3,4)  Return r1                  (2 params)
//   3 return_third    fn    [4,5)  Return r2                  (2 params)
//   4 caller          fn    [5,7)  CallGraph sum_args(r0, r1) -> r2; Return r2
VM make_vm_frame_probe_vm() {
    auto program = std::make_shared<Program>();
    program->name = "frame_probe";
    program->max_registers = 4;
    program->node_guids = {100, 101, 102, 103, 104};

    const auto add_chunk = [&program](const char* chunk_name, bool is_event, u32 begin, u32 end,
                                      u32 parameter_count) {
        Chunk chunk;
        chunk.name = chunk_name;
        chunk.is_event = is_event;
        chunk.begin = begin;
        chunk.end = end;
        chunk.parameter_count = parameter_count;
        chunk.parameter_types.assign(parameter_count, ValueType::Int);
        chunk.return_type = ValueType::Int;
        chunk.max_registers = 4;
        program->chunks.push_back(std::move(chunk));
    };
    add_chunk("begin_play", true, 0, 1, 0);
    add_chunk("sum_args", false, 1, 3, 2);
    add_chunk("return_second", false, 3, 4, 2);
    add_chunk("return_third", false, 4, 5, 2);
    add_chunk("caller", false, 5, 7, 2);

    Instruction nop;
    program->code.push_back(nop);
    Instruction add;
    add.opcode = Op::Add;
    add.dst = 2;
    add.a = 0;
    add.b = 1;
    program->code.push_back(add);
    Instruction return_second_value;
    return_second_value.opcode = Op::Return;
    return_second_value.a = 2;
    program->code.push_back(return_second_value);
    Instruction return_r1;
    return_r1.opcode = Op::Return;
    return_r1.a = 1;
    program->code.push_back(return_r1);
    Instruction return_r2;
    return_r2.opcode = Op::Return;
    return_r2.a = 2;
    program->code.push_back(return_r2);
    Instruction call_sum;
    call_sum.opcode = Op::CallGraph;
    call_sum.dst = 2;
    call_sum.a = 0;
    call_sum.b = 2;
    call_sum.imm = 1; // chunk 1 (sum_args)
    program->code.push_back(call_sum);
    Instruction return_call;
    return_call.opcode = Op::Return;
    return_call.a = 2;
    program->code.push_back(return_call);

    program->code_nodes = {0, 1, 1, 2, 3, 4, 4};
    VM vm(11);
    vm.bind(program, nullptr);
    CHECK(vm.program() != nullptr);
    return vm;
}

} // namespace

TEST_CASE(blueprint_int_arithmetic_never_traps_the_process) {
    // INT64_MIN / -1 is the quotient the CPU refuses: the hardware raises #DE and the
    // process dies on SIGFPE, so a graph holding those two literals crashed the game
    // instead of reporting a VM error. Add/Subtract/Multiply wrap at 64 bits, which is
    // what the two's-complement result has always been, now without signed overflow.
    Value value;
    const RunReport overflow = run_int_arithmetic(ArithmeticOp::Divide,
                                                  std::numeric_limits<i64>::min(), -1, &value);
    CHECK(!overflow.errors.empty());

    const RunReport wrapped_add =
        run_int_arithmetic(ArithmeticOp::Add, std::numeric_limits<i64>::max(), 1, &value);
    CHECK(wrapped_add.errors.empty());
    CHECK(value.as_int() == std::numeric_limits<i64>::min());

    const RunReport wrapped_multiply =
        run_int_arithmetic(ArithmeticOp::Multiply, std::numeric_limits<i64>::max(), 2, &value);
    CHECK(wrapped_multiply.errors.empty());
    CHECK(value.as_int() == -2);

    const RunReport division_by_zero = run_int_arithmetic(ArithmeticOp::Divide, 8, 0, &value);
    CHECK(!division_by_zero.errors.empty());

    const RunReport ordinary = run_int_arithmetic(ArithmeticOp::Divide, -8, -1, &value);
    CHECK(ordinary.errors.empty());
    CHECK(value.as_int() == 8);
}

TEST_CASE(blueprint_graph_json_rejects_hostile_input_without_crashing) {
    // The reader is recursive descent over a file that can come from anywhere. Deep
    // nesting used to overflow the stack around 2000 open brackets and kill the
    // process; a number that runs to the end of the buffer, a number JSON forbids
    // (hex, nan, infinity) and a truncated document must all be rejected instead.
    std::string deep(5000, '[');
    deep += std::string(5000, ']');
    const std::string cases[] = {
        deep,
        R"({"format": 1e999})",
        R"({"format": 0x10})",
        R"({"format": nan})",
        R"({"format": -})",
        "{\"a\": 1}",
        "",
        "{",
        R"("text")",
        "12345",
    };
    for (const std::string& text : cases) {
        Graph graph;
        std::string error;
        CHECK(!graph_from_json(text, graph, &error));
        CHECK(!error.empty());
    }

    // A number at the very end of a view that is not NUL terminated.
    const std::string tail = R"({"format": 1)";
    const std::string_view view(tail.data(), tail.size());
    Graph graph;
    std::string error;
    CHECK(!graph_from_json(view, graph, &error));

    // The shallow nesting a real graph uses still loads.
    Graph demo = build_demo_door_graph();
    Graph loaded;
    REQUIRE(graph_from_json(graph_to_json(demo), loaded, &error));
}

TEST_CASE(blueprint_graph_json_roundtrip_is_byte_stable) {
    Graph graph = build_demo_door_graph();
    const std::vector<Diagnostic> diagnostics = validate_graph(graph);
    CHECK(!has_errors(diagnostics));
    const std::string first = graph_to_json(graph);
    Graph loaded;
    std::string error;
    REQUIRE(graph_from_json(first, loaded, &error));
    CHECK(error.empty());
    CHECK(loaded.id == graph.id);
    CHECK(loaded.kind == graph.kind);
    CHECK(loaded.name == graph.name);
    CHECK(loaded.nodes.size() == graph.nodes.size());
    CHECK(loaded.links.size() == graph.links.size());
    CHECK(loaded.variables.size() == graph.variables.size());
    const std::string second = graph_to_json(loaded);
    CHECK(first == second);
    CHECK(!has_errors(validate_graph(loaded)));

    // Coordinates are written as f64 text and read back through the same path.
    graph.nodes.front().x = -1234.5f;
    graph.nodes.front().y = 0.001f;
    Graph placed;
    REQUIRE(graph_from_json(graph_to_json(graph), placed, &error));
    CHECK(placed.nodes.front().x == -1234.5f);
    CHECK(placed.nodes.front().y == 0.001f);
    const std::string moved = graph_to_json(graph);

    const auto path =
        test::process_temp_directory("whale_blueprint_roundtrip") / "graph.whalebp";
    REQUIRE(save_graph(path, graph, &error));
    Graph from_disk;
    REQUIRE(load_graph(path, from_disk, &error));
    CHECK(graph_to_json(from_disk) == moved);
    std::filesystem::remove(path);
}

TEST_CASE(blueprint_event_tick_branch_variable_and_native_calls) {
    DemoRun run = run_demo_ticks(4);
    CHECK(run.open == 3);
    CHECK(run.closed == 1);
    REQUIRE(run.variables.size() == 2);
    CHECK(run.variables[0].type == ValueType::Int);
    CHECK(run.variables[0].as_int() == 0);
    CHECK(run.variables[1].as_bool());

    // Determinism: the same graph, natives and inputs produce the same values
    // and instruction count.
    const DemoRun again = run_demo_ticks(4);
    CHECK(again.instructions == run.instructions);
    CHECK(again.open == run.open);
    CHECK(again.closed == run.closed);
    REQUIRE(again.variables.size() == run.variables.size());
    for (usize index = 0; index < run.variables.size(); ++index) {
        CHECK(again.variables[index].type == run.variables[index].type);
        CHECK(again.variables[index].data.i == run.variables[index].data.i);
    }
}

TEST_CASE(blueprint_event_dispatch_kinds_and_custom_event) {
    Graph graph;
    graph.kind = GraphKind::Event;
    graph.name = "BP_Events";
    graph.id = graph.allocate_guid();
    int hits = 0;
    Runtime runtime;
    runtime.natives().add("event.hit", {}, ValueType::None, false,
                          [&hits](const Value*, u32) {
                              ++hits;
                              return Value::none();
                          });
    auto add_hit_chain = [&graph](EventKind kind, const char* name, f32 x, f32 y) {
        Node& event = add_event_node(graph, kind, name, x, y);
        Node& call = add_call(graph, "event.hit", {}, PinType::Exec, false, x + 240.0f, y);
        (void)graph.connect(node_pin(event, "then", PinDirection::Output)->id,
                      node_pin(call, "exec", PinDirection::Input)->id);
    };
    add_hit_chain(EventKind::Interact, "Interact", 30.0f, 40.0f);
    add_hit_chain(EventKind::TriggerEnter, "TriggerEnter", 30.0f, 140.0f);
    add_hit_chain(EventKind::TriggerExit, "TriggerExit", 30.0f, 240.0f);
    add_hit_chain(EventKind::Timer, "Timer", 30.0f, 340.0f);
    add_hit_chain(EventKind::Custom, "OnUsed", 30.0f, 440.0f);

    CHECK(!has_errors(validate_graph(graph)));
    const u64 asset = runtime.add_asset("BP_Events", graph);
    REQUIRE(runtime.find_asset(asset) != nullptr);
    REQUIRE(runtime.find_asset(asset)->program != nullptr);
    const InstanceId instance = runtime.spawn(asset);
    REQUIRE(instance != 0);

    const Value other = Value::integer(42);
    CHECK(runtime.dispatch(EventKind::Interact, &other, 1).completed == 1);
    CHECK(runtime.dispatch(EventKind::TriggerEnter, &other, 1).completed == 1);
    CHECK(runtime.dispatch(EventKind::TriggerExit, &other, 1).completed == 1);
    const Value elapsed = Value::real(0.5);
    CHECK(runtime.dispatch(EventKind::Timer, &elapsed, 1).completed == 1);
    CHECK(runtime.dispatch_custom("OnUsed").completed == 1);
    CHECK(hits == 5);

    // A custom name with no node does not enter an instance.
    CHECK(runtime.dispatch_custom("Missing").instances == 0);
}

TEST_CASE(blueprint_function_graph_call_returns_value) {
    Runtime runtime;
    const u64 asset = runtime.add_asset("F_AddOne", build_function_graph());
    const BlueprintAsset* compiled = runtime.find_asset(asset);
    REQUIRE(compiled != nullptr);
    REQUIRE(compiled->program != nullptr);
    CHECK(compiled->program->kind == GraphKind::Function);
    REQUIRE(compiled->program->chunks.size() == 1);
    CHECK(compiled->program->chunks[0].parameter_count == 1);
    const InstanceId instance = runtime.spawn(asset);
    REQUIRE(instance != 0);

    Value result = Value::none();
    const Value argument = Value::integer(3);
    std::string error;
    REQUIRE(runtime.call_function(instance, &argument, 1, result, &error));
    CHECK(error.empty());
    CHECK(result.type == ValueType::Int);
    CHECK(result.as_int() == 4);

    const Value negative = Value::integer(-11);
    REQUIRE(runtime.call_function(instance, &negative, 1, result, &error));
    CHECK(result.as_int() == -10);

    // Calling the event entry as a function is rejected.
    const u64 demo_asset = runtime.add_asset("BP_Demo", build_demo_door_graph());
    DoorCounters counters;
    register_door_natives(runtime.natives(), &counters);
    const InstanceId demo = runtime.spawn(demo_asset);
    CHECK(!runtime.call_function(demo, nullptr, 0, result, &error));
    CHECK(!error.empty());
}

TEST_CASE(blueprint_debugger_breakpoint_step_continue_and_watch) {
    Graph graph = build_demo_door_graph();
    Node* gold_set = find_node(graph, NodeKind::VariableSet, 900.0f);
    REQUIRE(gold_set != nullptr);
    const Guid breakpoint_node = gold_set->id;
    // The decrement is reached from the door.open call in the branch's true path.
    const Guid tick_call_node = find_node(graph, NodeKind::Call, 600.0f)->id;

    Runtime runtime;
    DoorCounters counters;
    register_door_natives(runtime.natives(), &counters);
    Debugger debugger;
    runtime.set_debugger(&debugger);
    const u64 asset = runtime.add_asset("BP_Demo", graph);
    const InstanceId instance = runtime.spawn(asset);
    (void)runtime.begin_play();

    debugger.add_watch("Gold");
    debugger.set_node_breakpoint(breakpoint_node, true);
    const RunReport paused = runtime.tick(1.0f / 60.0f);
    CHECK(paused.paused);
    CHECK(debugger.paused());
    const DebuggerState& state = debugger.state();
    CHECK(state.instance == instance);
    CHECK(state.node == breakpoint_node);
    CHECK(state.previous_node == tick_call_node);
    CHECK(state.entry_name == "tick");
    REQUIRE(state.variables.size() == 2);
    CHECK(state.variables[0].name == "Gold");
    CHECK(state.variables[0].value == "3");
    REQUIRE(state.watches.size() == 1);
    CHECK(state.watches[0].found);
    CHECK(state.watches[0].value == "3");
    const u32 instructions_at_break = state.instructions;

    // Stepping executes exactly one instruction and stops at the next.
    const RunReport stepped = runtime.resume_paused(true);
    CHECK(stepped.paused);
    CHECK(debugger.state().instructions > instructions_at_break);
    CHECK(debugger.state().node != Guid{0});

    // Continue leaves the node breakpoint and completes the tick.
    const RunReport finished = runtime.resume_paused(false);
    CHECK(!finished.paused);
    CHECK(finished.completed == 1);
    CHECK(!debugger.paused());
    const BlueprintInstance* found = runtime.find_instance(instance);
    REQUIRE(found != nullptr);
    CHECK(found->vm.variable_value(0)->as_int() == 2);

    // Instruction breakpoint: stop at the exact program counter even with the
    // node breakpoint cleared.
    debugger.clear_breakpoints();
    const BlueprintAsset* blueprint = runtime.find_asset(asset);
    REQUIRE(blueprint != nullptr);
    REQUIRE(blueprint->program != nullptr);
    const Node* branch = find_node(graph, NodeKind::Branch);
    REQUIRE(branch != nullptr);
    u32 branch_index = 0;
    for (usize index = 0; index < graph.nodes.size(); ++index) {
        if (graph.nodes[index].id == branch->id) {
            branch_index = static_cast<u32>(index);
        }
    }
    u32 branch_pc = 0;
    bool found_pc = false;
    for (usize pc = 0; pc < blueprint->program->code_nodes.size(); ++pc) {
        if (blueprint->program->code_nodes[pc] == branch_index) {
            branch_pc = static_cast<u32>(pc);
            found_pc = true;
            break;
        }
    }
    REQUIRE(found_pc);
    // Chunks partition the flat code array; the breakpoint key includes the chunk
    // index, so look up the event chunk that owns the branch instruction.
    u32 branch_chunk = 0;
    for (usize chunk = 0; chunk < blueprint->program->chunks.size(); ++chunk) {
        const Chunk& candidate = blueprint->program->chunks[chunk];
        if (branch_pc >= candidate.begin && branch_pc < candidate.end) {
            branch_chunk = static_cast<u32>(chunk);
            break;
        }
    }
    debugger.set_instruction_breakpoint(branch_chunk, branch_pc, true);
    const RunReport instruction_pause = runtime.tick(1.0f / 60.0f);
    CHECK(instruction_pause.paused);
    CHECK(debugger.state().pc == branch_pc);
    CHECK(debugger.state().node == branch->id);
    (void)runtime.resume_paused(false);
}

TEST_CASE(blueprint_debugger_pause_all) {
    Runtime runtime;
    DoorCounters counters;
    register_door_natives(runtime.natives(), &counters);
    Debugger debugger;
    runtime.set_debugger(&debugger);
    const u64 asset = runtime.add_asset("BP_Demo", build_demo_door_graph());
    (void)runtime.spawn(asset);
    (void)runtime.begin_play();

    debugger.pause_all();
    const RunReport pause = runtime.tick(1.0f / 60.0f);
    CHECK(pause.paused);
    CHECK(debugger.state().status == "pause all");
    const RunReport resumed = runtime.resume_paused(false);
    CHECK(!resumed.paused);
    CHECK(resumed.completed == 1);
}

TEST_CASE(blueprint_hot_reload_preserves_matching_variables) {
    Runtime runtime;
    DoorCounters counters;
    register_door_natives(runtime.natives(), &counters);
    Graph graph = build_demo_door_graph();
    const u64 asset = runtime.add_asset("BP_Demo", graph);
    const InstanceId instance = runtime.spawn(asset);
    (void)runtime.begin_play();
    BlueprintInstance* found = runtime.find_instance(instance);
    REQUIRE(found != nullptr);
    CHECK(found->vm.variable_value(0)->as_int() == 3);
    found->vm.set_variable_value(0, Value::integer(7));
    const u64 old_hash = runtime.find_asset(asset)->hash;

    // New program: Gold's default changes, a new variable appears. The live
    // value of Gold (7) must survive; Score starts at its default.
    Graph changed = graph;
    changed.variables[0].default_value = Literal::of_int(99);
    add_variable(changed, "Score", ValueType::Int, Literal::of_int(0));
    const ReloadReport reload = runtime.reload_asset(asset, changed);
    CHECK(reload.ok);
    CHECK(reload.new_hash != old_hash);
    CHECK(reload.preserved_values >= 2);
    CHECK(reload.reset_values == 1);
    CHECK(!reload.warnings.empty());
    found = runtime.find_instance(instance);
    REQUIRE(found != nullptr);
    CHECK(found->vm.variable_value(0)->as_int() == 7);
    CHECK(found->vm.variable_value(2)->as_int() == 0);
    CHECK(runtime.find_asset(asset)->generation == 2);

    // A second asset with the same graph uses the cached program.
    const usize cache_size = runtime.program_cache_size();
    const u64 second = runtime.add_asset("BP_Demo_Copy", changed);
    CHECK(runtime.program_cache_size() == cache_size);
    CHECK(runtime.find_asset(second)->program == runtime.find_asset(asset)->program);

    // A broken graph keeps the last good program and live values.
    Graph broken = changed;
    Node& begin = add_event_node(broken, EventKind::BeginPlay, "BeginPlayBroken", 30.0f, 40.0f);
    Node& call = add_call(broken, "missing.native", {}, PinType::Exec, false, 300.0f, 40.0f);
    (void)broken.connect(node_pin(begin, "then", PinDirection::Output)->id,
                   node_pin(call, "exec", PinDirection::Input)->id);
    const ReloadReport failed = runtime.reload_asset(asset, broken);
    CHECK(!failed.ok);
    CHECK(!failed.diagnostics.empty());
    CHECK(runtime.find_asset(asset)->hash == reload.new_hash);
    found = runtime.find_instance(instance);
    REQUIRE(found != nullptr);
    CHECK(found->vm.variable_value(0)->as_int() == 7);
}

TEST_CASE(blueprint_vm_refuses_a_program_with_out_of_range_registers) {
    // reg() indexes the register file without a check, and the register file is sized from
    // Program::max_registers. A program that names a register past that limit would write
    // outside the file, so bind() now refuses it and logs instead of running it.
    const auto make_program = []() {
        auto program = std::make_shared<Program>();
        program->kind = GraphKind::Event;
        program->name = "bad_registers";
        program->max_registers = 2;
        program->node_guids.push_back(1);
        Chunk chunk;
        chunk.is_event = true;
        chunk.event_kind = EventKind::BeginPlay;
        chunk.begin = 0;
        chunk.end = 2;
        chunk.max_registers = 2;
        program->chunks.push_back(chunk);
        program->constants.push_back(Value::integer(7));
        Instruction load;
        load.opcode = Op::LoadConst;
        load.dst = 200;
        load.imm = 0;
        program->code.push_back(load);
        Instruction end;
        end.opcode = Op::End;
        program->code.push_back(end);
        program->code_nodes.assign(program->code.size(), 0);
        return program;
    };

    auto broken = make_program();
    VM vm(1);
    vm.bind(broken, nullptr);
    CHECK(vm.program() == nullptr);
    const VmSummary refused = vm.run({}, 100);
    CHECK(refused.result == VmResult::NoEntry);

    auto valid = make_program();
    valid->code.front().dst = 1;
    vm.bind(valid, nullptr);
    REQUIRE(vm.program() != nullptr);
    REQUIRE(vm.begin_event(EventKind::BeginPlay, "", nullptr, 0));
    const VmSummary summary = vm.run({}, 100);
    CHECK(summary.result == VmResult::Completed);
}

TEST_CASE(blueprint_vm_watchdog_stops_a_runaway_program) {
    auto program = std::make_shared<Program>();
    program->kind = GraphKind::Event;
    program->name = "runaway";
    program->max_registers = 1;
    program->node_guids.push_back(1);
    Chunk chunk;
    chunk.is_event = true;
    chunk.event_kind = EventKind::Tick;
    chunk.begin = 0;
    chunk.end = 1;
    chunk.max_registers = 1;
    chunk.parameter_count = 1;
    chunk.parameter_types = {ValueType::Float};
    program->chunks.push_back(chunk);
    Instruction jump;
    jump.opcode = Op::Jump;
    jump.imm = 0;
    program->code.push_back(jump);
    program->code_nodes.push_back(0);

    NativeLibrary natives;
    VM vm(7);
    vm.bind(program, &natives);
    const Value delta = Value::real(1.0 / 60.0);
    REQUIRE(vm.begin_event(EventKind::Tick, "", &delta, 1));
    const VmSummary summary = vm.run({}, 100);
    CHECK(summary.result == VmResult::BudgetExceeded);
    CHECK(summary.instructions == 101);
    CHECK(summary.error.find("budget") != std::string::npos);
    CHECK(vm.frame_count() == 0);
    CHECK(!vm.paused());
}

TEST_CASE(blueprint_validation_and_compile_diagnostics) {
    // Manually inserted link with mismatched types.
    Graph graph = build_demo_door_graph();
    const Node* literal_false = nullptr;
    const Pin* bool_value = nullptr;
    const Pin* int_input = nullptr;
    for (const Node& node : graph.nodes) {
        if (node.kind == NodeKind::Literal && node.literal.type == ValueType::Bool) {
            literal_false = &node;
            bool_value = node_pin(node, "value", PinDirection::Output);
        }
        if (node.kind == NodeKind::VariableSet && int_input == nullptr &&
            node.name == "Set Gold") {
            int_input = node_pin(node, "value", PinDirection::Input);
        }
    }
    REQUIRE(literal_false != nullptr);
    REQUIRE(bool_value != nullptr);
    REQUIRE(int_input != nullptr);
    Link bad;
    bad.id = graph.allocate_guid();
    bad.from_pin = bool_value->id;
    bad.to_pin = int_input->id;
    graph.links.push_back(bad);
    CHECK(has_errors(validate_graph(graph)));

    // Exec cycle between two branch nodes.
    Graph cycle;
    cycle.kind = GraphKind::Event;
    cycle.name = "cycle";
    add_event_node(cycle, EventKind::BeginPlay, "BeginPlay", 0.0f, 0.0f);
    Node& first = add_branch(cycle, 200.0f, 0.0f);
    Node& second = add_branch(cycle, 400.0f, 0.0f);
    CHECK(cycle.connect(node_pin(first, "true", PinDirection::Output)->id,
                        node_pin(second, "exec", PinDirection::Input)->id));
    CHECK(cycle.connect(node_pin(second, "true", PinDirection::Output)->id,
                        node_pin(first, "exec", PinDirection::Input)->id));
    bool cycle_reported = false;
    for (const Diagnostic& diagnostic : validate_graph(cycle)) {
        if (diagnostic.severity == DiagnosticSeverity::Error &&
            diagnostic.message.find("cycle") != std::string::npos) {
            cycle_reported = true;
        }
    }
    CHECK(cycle_reported);

    // Unknown native function is a compile error, not a validation error.
    Graph call_graph;
    call_graph.kind = GraphKind::Event;
    call_graph.name = "missing call";
    Node& event = add_event_node(call_graph, EventKind::BeginPlay, "BeginPlay", 0.0f, 0.0f);
    Node& call = add_call(call_graph, "does.not.exist", {}, PinType::Exec, false, 250.0f, 0.0f);
    (void)call_graph.connect(node_pin(event, "then", PinDirection::Output)->id,
                       node_pin(call, "exec", PinDirection::Input)->id);
    NativeLibrary natives;
    const CompileResult compiled = compile_graph(call_graph, natives);
    CHECK(!compiled.ok);
    CHECK(has_errors(compiled.diagnostics));

    // Future format versions are rejected instead of being half-read.
    Graph ignored;
    std::string error;
    CHECK(!graph_from_json("{\"format\": 99}", ignored, &error));
    CHECK(error.find("version") != std::string::npos);
}

// Compile readiness.
// read-only compile state. Whale compiles
// synchronously, so Compiling is never observed.
TEST_CASE(blueprint_compile_readiness_successful_compile_is_up_to_date) {
    Runtime runtime;
    DoorCounters counters;
    register_door_natives(runtime.natives(), &counters);
    runtime.set_compile_readiness_enabled(true);
    CHECK(runtime.compile_readiness_enabled());

    Graph graph = build_demo_door_graph();
    const u64 asset = runtime.add_asset("BP_Ready", graph);
    REQUIRE(runtime.find_asset(asset) != nullptr);
    const u32 generation = runtime.find_asset(asset)->generation;
    const Program* program = runtime.find_asset(asset)->program.get();
    REQUIRE(program != nullptr);
    const u64 reloads = runtime.reload_count();

    const ReloadReport reload = runtime.reload_asset(asset, graph);
    CHECK(reload.ok);
    CHECK(runtime.compile_state(asset) == CompileReadiness::UpToDate);
    const CompileReadinessSummary summary = runtime.compile_state_summary();
    CHECK(summary.worst == CompileReadiness::UpToDate);
    CHECK(summary.counts.up_to_date == 1);
    CHECK(summary.counts.stale == 0);
    CHECK(summary.counts.failed == 0);
    CHECK(summary.counts.excluded == 0);
    CHECK(runtime.find_asset(asset)->generation == generation + 1);
    CHECK(runtime.find_asset(asset)->program.get() == program);
    CHECK(runtime.reload_count() == reloads + 1);
}

TEST_CASE(blueprint_compile_readiness_edit_without_compile_is_stale) {
    Runtime runtime;
    DoorCounters counters;
    register_door_natives(runtime.natives(), &counters);
    runtime.set_compile_readiness_enabled(true);
    Graph graph = build_demo_door_graph();
    const u64 asset = runtime.add_asset("BP_Stale", graph);
    const InstanceId instance = runtime.spawn(asset);
    REQUIRE(instance != 0);
    (void)runtime.begin_play();
    BlueprintInstance* found = runtime.find_instance(instance);
    REQUIRE(found != nullptr);
    const std::vector<Value> values_before = found->vm.variable_values();
    const Program* program = runtime.find_asset(asset)->program.get();
    const u32 generation = runtime.find_asset(asset)->generation;
    const u64 reloads = runtime.reload_count();
    const u64 binds = runtime.bind_count();

    Graph edited = graph;
    edited.variables[0].default_value = Literal::of_int(17);
    runtime.note_authored_graph(asset, edited);

    CHECK(runtime.compile_state(asset) == CompileReadiness::Stale);
    // Host path: the editor passes its own authoring hash without compiling.
    CHECK(runtime.compile_state(asset, hash_graph(edited)) == CompileReadiness::Stale);
    const CompileReadinessSummary summary = runtime.compile_state_summary();
    CHECK(summary.worst == CompileReadiness::Stale);
    CHECK(summary.counts.up_to_date == 0);
    CHECK(summary.counts.stale == 1);
    CHECK(summary.counts.failed == 0);
    CHECK(summary.counts.excluded == 0);
    CHECK(runtime.find_asset(asset)->program.get() == program);
    CHECK(runtime.find_asset(asset)->generation == generation);
    CHECK(runtime.reload_count() == reloads);
    CHECK(runtime.bind_count() == binds);
    CHECK(runtime.bind_count() == 0);
    found = runtime.find_instance(instance);
    REQUIRE(found != nullptr);
    const std::vector<Value> values_after = found->vm.variable_values();
    REQUIRE(values_after.size() == values_before.size());
    for (usize index = 0; index < values_before.size(); ++index) {
        CHECK(values_after[index].type == values_before[index].type);
        CHECK(values_after[index].data.i == values_before[index].data.i);
    }

    // A successful reload clears the edit, after which an in-place graph change
    // is detected as Stale by the single-argument query too.
    CHECK(runtime.reload_asset(asset, graph).ok);
    CHECK(runtime.compile_state(asset) == CompileReadiness::UpToDate);
    runtime.find_asset(asset)->graph.variables[0].default_value = Literal::of_int(23);
    CHECK(runtime.compile_state(asset) == CompileReadiness::Stale);
}

TEST_CASE(blueprint_compile_readiness_failed_compile_is_failed) {
    Runtime runtime;
    DoorCounters counters;
    register_door_natives(runtime.natives(), &counters);
    runtime.set_compile_readiness_enabled(true);
    Graph graph = build_demo_door_graph();
    const u64 asset = runtime.add_asset("BP_Fail", graph);
    const InstanceId instance = runtime.spawn(asset);
    REQUIRE(instance != 0);
    (void)runtime.begin_play();
    const Program* program = runtime.find_asset(asset)->program.get();
    REQUIRE(program != nullptr);
    const u64 old_hash = runtime.find_asset(asset)->hash;

    Graph broken = graph;
    Node& begin = add_event_node(broken, EventKind::BeginPlay, "BeginPlayBroken", 30.0f, 40.0f);
    Node& call = add_call(broken, "missing.native", {}, PinType::Exec, false, 300.0f, 40.0f);
    (void)broken.connect(node_pin(begin, "then", PinDirection::Output)->id,
                         node_pin(call, "exec", PinDirection::Input)->id);

    const ReloadReport failed = runtime.reload_asset(asset, broken);
    CHECK(!failed.ok);
    CHECK(!failed.diagnostics.empty());
    CHECK(failed.new_hash != old_hash); // Authored (rejected) hash != compiled hash.
    CompileReadinessState details{};
    REQUIRE(runtime.compile_readiness_state(asset, details));
    CHECK(!details.last_compile_ok);
    CHECK(details.has_program);
    CHECK(details.compiled_hash == old_hash);
    CHECK(details.authored_hash == details.compiled_hash); // Rejected edit not accepted.
    CHECK(runtime.compile_state(asset) == CompileReadiness::Failed);
    CHECK(runtime.find_asset(asset)->program.get() == program);
    CHECK(runtime.find_asset(asset)->hash == old_hash);
    BlueprintInstance* found = runtime.find_instance(instance);
    REQUIRE(found != nullptr);
    CHECK(found->vm.variable_value(0)->as_int() == 3);
}

TEST_CASE(blueprint_compile_readiness_queries_do_not_recompile) {
    Runtime runtime;
    DoorCounters counters;
    register_door_natives(runtime.natives(), &counters);
    runtime.set_compile_readiness_enabled(true);
    Graph graph = build_demo_door_graph();
    const u64 asset = runtime.add_asset("BP_ReadOnly", graph);
    const InstanceId instance = runtime.spawn(asset);
    REQUIRE(instance != 0);
    (void)runtime.begin_play();
    BlueprintInstance* found = runtime.find_instance(instance);
    REQUIRE(found != nullptr);
    found->vm.set_variable_value(0, Value::integer(7));

    const u32 generation = runtime.find_asset(asset)->generation;
    const usize cache_size = runtime.program_cache_size();
    const Program* program = runtime.find_asset(asset)->program.get();
    const u64 reloads = runtime.reload_count();
    const u64 binds = runtime.bind_count();
    const usize diagnostics = runtime.find_asset(asset)->diagnostics.size();
    const std::string first_diagnostic = diagnostics > 0
                                             ? runtime.find_asset(asset)->diagnostics[0].message
                                             : std::string{};
    const std::vector<Value> values_before = found->vm.variable_values();

    for (u32 index = 0; index < 5; ++index) {
        CHECK(runtime.compile_state(asset) == CompileReadiness::UpToDate);
        (void)runtime.compile_state_summary();
        CompileReadinessState details{};
        CHECK(runtime.compile_readiness_state(asset, details));
    }
    CHECK(runtime.find_asset(asset)->generation == generation);
    CHECK(runtime.program_cache_size() == cache_size);
    CHECK(runtime.find_asset(asset)->program.get() == program);
    CHECK(runtime.reload_count() == reloads);
    CHECK(runtime.bind_count() == binds);
    CHECK(runtime.find_asset(asset)->diagnostics.size() == diagnostics);
    if (diagnostics > 0) {
        CHECK(runtime.find_asset(asset)->diagnostics[0].message == first_diagnostic);
    }
    found = runtime.find_instance(instance);
    REQUIRE(found != nullptr);
    const std::vector<Value> values_after = found->vm.variable_values();
    REQUIRE(values_after.size() == values_before.size());
    for (usize index = 0; index < values_before.size(); ++index) {
        CHECK(values_after[index].data.i == values_before[index].data.i);
    }
}

TEST_CASE(blueprint_compile_readiness_fixed_source_reload_is_up_to_date) {
    Runtime runtime;
    DoorCounters counters;
    register_door_natives(runtime.natives(), &counters);
    runtime.set_compile_readiness_enabled(true);
    Graph graph = build_demo_door_graph();
    const u64 asset = runtime.add_asset("BP_Fix", graph);
    const InstanceId instance = runtime.spawn(asset);
    REQUIRE(instance != 0);
    (void)runtime.begin_play();
    BlueprintInstance* found = runtime.find_instance(instance);
    REQUIRE(found != nullptr);
    found->vm.set_variable_value(0, Value::integer(7));

    Graph broken = graph;
    Node& begin = add_event_node(broken, EventKind::BeginPlay, "BeginPlayBroken", 30.0f, 40.0f);
    Node& call = add_call(broken, "missing.native", {}, PinType::Exec, false, 300.0f, 40.0f);
    (void)broken.connect(node_pin(begin, "then", PinDirection::Output)->id,
                         node_pin(call, "exec", PinDirection::Input)->id);
    CHECK(!runtime.reload_asset(asset, broken).ok);
    CHECK(runtime.compile_state(asset) == CompileReadiness::Failed);

    Graph fixed = graph;
    fixed.variables[0].default_value = Literal::of_int(99);
    add_variable(fixed, "Score", ValueType::Int, Literal::of_int(0));
    const u32 generation = runtime.find_asset(asset)->generation;
    const ReloadReport reload = runtime.reload_asset(asset, fixed);
    CHECK(reload.ok);
    CHECK(reload.preserved_values >= 2);
    CHECK(reload.reset_values == 1);
    CHECK(runtime.compile_state(asset) == CompileReadiness::UpToDate);
    CHECK(runtime.compile_state_summary().counts.up_to_date == 1);
    CHECK(runtime.find_asset(asset)->generation == generation + 1);
    found = runtime.find_instance(instance);
    REQUIRE(found != nullptr);
    CHECK(found->vm.variable_value(0)->as_int() == 7);
    CHECK(found->vm.variable_value(2)->as_int() == 0);
}

TEST_CASE(blueprint_compile_readiness_cached_reload_up_to_date_without_diagnostics) {
    Runtime runtime;
    DoorCounters counters;
    register_door_natives(runtime.natives(), &counters);
    runtime.set_compile_readiness_enabled(true);
    Graph graph = build_demo_door_graph();
    const u64 asset = runtime.add_asset("BP_Cached", graph);

    Graph edited = graph;
    edited.variables[0].default_value = Literal::of_int(21);
    CHECK(runtime.reload_asset(asset, edited).ok);
    const u32 generation = runtime.find_asset(asset)->generation;

    Graph broken = edited;
    Node& begin = add_event_node(broken, EventKind::BeginPlay, "BeginPlayBroken", 30.0f, 40.0f);
    Node& call = add_call(broken, "missing.native", {}, PinType::Exec, false, 300.0f, 40.0f);
    (void)broken.connect(node_pin(begin, "then", PinDirection::Output)->id,
                         node_pin(call, "exec", PinDirection::Input)->id);
    const ReloadReport failed = runtime.reload_asset(asset, broken);
    CHECK(!failed.ok);
    CHECK(runtime.compile_state(asset) == CompileReadiness::Failed);

    const ReloadReport cached = runtime.reload_asset(asset, edited);
    CHECK(cached.ok);
    CHECK(cached.from_cache);
    CHECK(cached.diagnostics.empty());
    CHECK(runtime.compile_state(asset) == CompileReadiness::UpToDate);
    CHECK(runtime.find_asset(asset)->diagnostics.empty());
    CHECK(runtime.find_asset(asset)->generation == generation + 1);

    // A forced (non-cached) reload of the broken source restores diagnostics
    // and latches the failure again.
    runtime.clear_program_cache();
    const ReloadReport forced = runtime.reload_asset(asset, broken);
    CHECK(!forced.ok);
    CHECK(!forced.diagnostics.empty());
    CHECK(runtime.compile_state(asset) == CompileReadiness::Failed);
}

TEST_CASE(blueprint_compile_readiness_aggregate_and_excluded_assets) {
    Runtime runtime;
    DoorCounters counters;
    register_door_natives(runtime.natives(), &counters);
    runtime.set_compile_readiness_enabled(true);
    Graph graph = build_demo_door_graph();

    // Asset A: edited after a good compile -> Stale.
    const u64 stale_asset = runtime.add_asset("BP_Stale_A", graph);
    Graph edited = graph;
    edited.variables[0].default_value = Literal::of_int(31);
    runtime.note_authored_graph(stale_asset, edited);
    CHECK(runtime.compile_state(stale_asset) == CompileReadiness::Stale);

    // Asset B: a latched compile failure -> Failed.
    const u64 failed_asset = runtime.add_asset("BP_Failed_B", graph);
    Graph broken = graph;
    Node& begin = add_event_node(broken, EventKind::BeginPlay, "BeginPlayBroken", 30.0f, 40.0f);
    Node& call = add_call(broken, "missing.native", {}, PinType::Exec, false, 300.0f, 40.0f);
    (void)broken.connect(node_pin(begin, "then", PinDirection::Output)->id,
                         node_pin(call, "exec", PinDirection::Input)->id);
    CHECK(!runtime.reload_asset(failed_asset, broken).ok);
    CHECK(runtime.compile_state(failed_asset) == CompileReadiness::Failed);

    const CompileReadinessSummary summary = runtime.compile_state_summary();
    CHECK(summary.counts.up_to_date == 0);
    CHECK(summary.counts.stale == 1);
    CHECK(summary.counts.failed == 1);
    CHECK(summary.counts.excluded == 0);
    // Worst-of ranking follows the contract: Stale outranks Failed.
    CHECK(summary.worst == CompileReadiness::Stale);

    // An asset that never produced a program is Excluded and is counted as such.
    Graph invalid = graph;
    Node& bad_begin = add_event_node(invalid, EventKind::BeginPlay, "BeginPlayBad", 30.0f, 40.0f);
    Node& bad_call = add_call(invalid, "still.missing", {}, PinType::Exec, false, 300.0f, 40.0f);
    (void)invalid.connect(node_pin(bad_begin, "then", PinDirection::Output)->id,
                          node_pin(bad_call, "exec", PinDirection::Input)->id);
    const u64 excluded_asset = runtime.add_asset("BP_NoProgram", invalid);
    REQUIRE(runtime.find_asset(excluded_asset) != nullptr);
    CHECK(runtime.find_asset(excluded_asset)->program == nullptr);
    CHECK(runtime.compile_state(excluded_asset) == CompileReadiness::Excluded);
    const CompileReadinessSummary with_excluded = runtime.compile_state_summary();
    CHECK(with_excluded.counts.excluded == 1);
    CHECK(with_excluded.worst == CompileReadiness::Stale);
}

TEST_CASE(blueprint_compile_readiness_opt_in_off_is_no_op) {
    Runtime runtime;
    DoorCounters counters;
    register_door_natives(runtime.natives(), &counters);
    CHECK(!runtime.compile_readiness_enabled());

    Graph graph = build_demo_door_graph();
    const u64 asset = runtime.add_asset("BP_Legacy", graph);
    const InstanceId instance = runtime.spawn(asset);
    REQUIRE(instance != 0);
    (void)runtime.begin_play();
    BlueprintInstance* found = runtime.find_instance(instance);
    REQUIRE(found != nullptr);
    found->vm.set_variable_value(0, Value::integer(7));

    Graph changed = graph;
    changed.variables[0].default_value = Literal::of_int(99);
    add_variable(changed, "Score", ValueType::Int, Literal::of_int(0));
    const ReloadReport reload = runtime.reload_asset(asset, changed);
    CHECK(reload.ok);
    CHECK(reload.preserved_values >= 2);
    CHECK(reload.reset_values == 1);
    CHECK(runtime.find_asset(asset)->generation == 2);

    // Existing last-good-program behaviour is unchanged while off.
    Graph broken = changed;
    Node& begin = add_event_node(broken, EventKind::BeginPlay, "BeginPlayBroken", 30.0f, 40.0f);
    Node& call = add_call(broken, "missing.native", {}, PinType::Exec, false, 300.0f, 40.0f);
    (void)broken.connect(node_pin(begin, "then", PinDirection::Output)->id,
                         node_pin(call, "exec", PinDirection::Input)->id);
    const ReloadReport failed = runtime.reload_asset(asset, broken);
    CHECK(!failed.ok);
    CHECK(!failed.diagnostics.empty());
    CHECK(runtime.find_asset(asset)->hash == reload.new_hash);
    found = runtime.find_instance(instance);
    REQUIRE(found != nullptr);
    CHECK(found->vm.variable_value(0)->as_int() == 7);

    // Every new query is a no-op while off, including the edit note.
    runtime.note_authored_graph(asset, broken);
    CHECK(runtime.compile_state(asset) == CompileReadiness::Excluded);
    CHECK(runtime.compile_state(asset, hash_graph(changed)) == CompileReadiness::Excluded);
    CHECK(runtime.compile_state_summary().worst == CompileReadiness::Excluded);
    const CompileReadinessSummary summary = runtime.compile_state_summary();
    CHECK(summary.counts.up_to_date == 0);
    CHECK(summary.counts.stale == 0);
    CHECK(summary.counts.failed == 0);
    CHECK(summary.counts.excluded == 0);
    CompileReadinessState details{};
    CHECK(!runtime.compile_readiness_state(asset, details));

    // Enabling after the fact does not synthesise rows: reload while enabled
    // starts recording from that point onwards.
    runtime.set_compile_readiness_enabled(true);
    CHECK(runtime.compile_state(asset) == CompileReadiness::Excluded);
    CHECK(runtime.reload_asset(asset, changed).ok);
    CHECK(runtime.compile_state(asset) == CompileReadiness::UpToDate);
}

TEST_CASE(blueprint_debugger_toggle_node_breakpoint_and_invalid_guid) {
    Debugger debugger;
    CHECK(!debugger.has_node_breakpoint(10));
    debugger.toggle_node_breakpoint(10);
    CHECK(debugger.has_node_breakpoint(10));
    CHECK(debugger.node_breakpoint_count() == 1);
    debugger.toggle_node_breakpoint(10);
    CHECK(!debugger.has_node_breakpoint(10));
    CHECK(debugger.node_breakpoint_count() == 0);

    // The invalid GUID never arms: toggle routes through set_node_breakpoint,
    // which guards it.
    debugger.toggle_node_breakpoint(kInvalidGuid);
    CHECK(!debugger.has_node_breakpoint(kInvalidGuid));
    CHECK(debugger.node_breakpoint_count() == 0);

    // Toggles are per-node and compose with the explicit setter.
    debugger.toggle_node_breakpoint(10);
    debugger.toggle_node_breakpoint(11);
    CHECK(debugger.node_breakpoint_count() == 2);
    debugger.toggle_node_breakpoint(10);
    CHECK(!debugger.has_node_breakpoint(10));
    CHECK(debugger.has_node_breakpoint(11));
    debugger.set_node_breakpoint(11, false);
    CHECK(!debugger.has_node_breakpoint(11));
}

TEST_CASE(blueprint_debugger_toggle_instruction_breakpoint) {
    VM vm = make_debugger_probe_vm();
    Debugger debugger;
    CHECK(!debugger.handle(vm)); // nothing armed

    debugger.toggle_instruction_breakpoint(0, 0);
    CHECK(debugger.handle(vm));
    CHECK(debugger.paused());
    CHECK(debugger.state().status == "instruction breakpoint");
    CHECK(debugger.state().pc == 0);

    // resume() makes handle() skip the current instruction once, so consume
    // that skip before judging the breakpoint itself.
    debugger.resume();
    CHECK(!debugger.handle(vm)); // skipped instruction
    CHECK(debugger.handle(vm));  // still armed: pauses again at the same pc
    CHECK(debugger.paused());

    debugger.toggle_instruction_breakpoint(0, 0); // off
    debugger.resume();
    CHECK(!debugger.handle(vm)); // skip
    CHECK(!debugger.handle(vm)); // disarmed

    // The key is (chunk, pc): a different chunk at the same pc does not hit.
    debugger.toggle_instruction_breakpoint(1, 0);
    CHECK(!debugger.handle(vm));
    debugger.toggle_instruction_breakpoint(1, 0);
}

TEST_CASE(blueprint_debugger_on_run_start_resets_node_tracking) {
    VM vm = make_debugger_probe_vm();
    Debugger debugger;
    debugger.toggle_node_breakpoint(4242);

    debugger.on_run_start(7);
    CHECK(debugger.state().instance == 7);
    CHECK(debugger.state().previous_node == kInvalidGuid);
    CHECK(debugger.handle(vm));
    CHECK(debugger.state().node == 4242);
    CHECK(debugger.state().status == "node breakpoint");
    // The same node again inside the same run is not a re-entry: no second hit.
    CHECK(!debugger.handle(vm));

    debugger.state().previous_node = 999;
    debugger.on_run_start(8);
    CHECK(debugger.state().instance == 8);
    CHECK(debugger.state().previous_node == kInvalidGuid);
    // on_run_start clears suppression/last-node without resuming the pause,
    // so the same node breakpoint fires again on the new run.
    CHECK(debugger.paused());
    CHECK(debugger.handle(vm));
    CHECK(debugger.state().status == "node breakpoint");
}

TEST_CASE(blueprint_debugger_notify_finished_status_and_pause_gate) {
    Debugger debugger;
    debugger.on_run_start(7);

    // A Paused result is not a finish: notify_finished is a no-op.
    debugger.state().paused = true;
    debugger.state().status = "sentinel";
    debugger.notify_finished(7, VmResult::Paused, "ignored");
    CHECK(debugger.paused());
    CHECK(debugger.state().status == "sentinel");

    // Matching instance: the pause clears and the status follows the result.
    debugger.notify_finished(7, VmResult::Completed, "");
    CHECK(!debugger.paused());
    CHECK(debugger.state().status == "instance 7 completed");

    debugger.state().paused = true;
    debugger.notify_finished(7, VmResult::BudgetExceeded, "budget 100 exceeded");
    CHECK(!debugger.paused());
    CHECK(debugger.state().status == "instance 7 watchdog: budget 100 exceeded");

    debugger.state().paused = true;
    debugger.notify_finished(7, VmResult::Error, "boom");
    CHECK(!debugger.paused());
    CHECK(debugger.state().status == "instance 7 error: boom");

    debugger.state().paused = true;
    debugger.notify_finished(7, VmResult::NoEntry, "");
    CHECK(!debugger.paused());
    CHECK(debugger.state().status == "instance 7 has no entry");

    // Disabled is not produced by VM::run today; only the shared pause-clear
    // for a matching instance is asserted, not any status text.
    debugger.state().paused = true;
    debugger.notify_finished(7, VmResult::Disabled, "ignored");
    CHECK(!debugger.paused());

    // Pause clearing is gated on the instance id.
    debugger.state().paused = true;
    debugger.notify_finished(99, VmResult::Completed, "");
    CHECK(debugger.paused());
}

TEST_CASE(blueprint_vm_begin_function_rejects_event_and_out_of_range_chunks) {
    VM vm = make_vm_frame_probe_vm();
    const Value args[] = {Value::integer(4), Value::integer(5)};

    CHECK(vm.frame_count() == 0);
    // Chunk 0 is the BeginPlay event chunk: begin_function only enters
    // non-event (function) chunks.
    CHECK(!vm.begin_function(0, args, 2));
    CHECK(vm.frame_count() == 0);
    // The probe program has five chunks (indices 0..4), so the size itself
    // and anything past it are out of range.
    CHECK(!vm.begin_function(5, args, 2));
    CHECK(!vm.begin_function(999, args, 2));
    CHECK(vm.frame_count() == 0);

    // A rejected entry does not disturb a live frame.
    REQUIRE(vm.begin_function(2, args, 2));
    CHECK(vm.current_chunk() == 2);
    CHECK(vm.current_pc() == 3);
    CHECK(!vm.begin_function(0, args, 2));
    CHECK(!vm.begin_function(99, args, 2));
    CHECK(vm.frame_count() == 1);
    CHECK(vm.current_chunk() == 2);
    CHECK(vm.current_pc() == 3);

    // An unbound VM has no chunks to enter.
    VM unbound(3);
    CHECK(!unbound.begin_function(1, args, 2));
    CHECK(unbound.frame_count() == 0);
    CHECK(unbound.current_chunk() == 0);
}

TEST_CASE(blueprint_vm_begin_function_copies_min_args_and_sets_pc) {
    VM vm = make_vm_frame_probe_vm();
    const Value three[] = {Value::integer(5), Value::integer(7), Value::integer(999)};

    // Exact entry state: one frame on chunk 1 with pc at the chunk begin (1),
    // as frame_info reports it, before any instruction runs.
    REQUIRE(vm.begin_function(1, three, 3));
    CHECK(vm.frame_count() == 1);
    CHECK(vm.current_chunk() == 1);
    CHECK(vm.current_pc() == 1);
    CHECK(vm.frame_info(0).chunk == 1);
    CHECK(vm.frame_info(0).pc == 1);
    CHECK(vm.frame_info(0).name == "sum_args");
    CHECK(vm.instructions_executed() == 0);

    // sum_args copies min(3 supplied, 2 parameters) args: r0=5, r1=7 (the
    // third argument is not a parameter), and Add/Return produce 12.
    VmSummary summary = vm.run();
    CHECK(summary.result == VmResult::Completed);
    CHECK(summary.instructions == 2);
    CHECK(vm.frame_count() == 0);
    CHECK(vm.last_return_value().type == ValueType::Int);
    CHECK(vm.last_return_value().as_int() == 12);

    // A fresh entry resets the previous return value and instruction count
    // before the new frame runs.
    REQUIRE(vm.begin_function(3, three, 3));
    CHECK(vm.current_chunk() == 3);
    CHECK(vm.current_pc() == 4);
    CHECK(vm.last_return_value().type == ValueType::None);
    CHECK(vm.instructions_executed() == 0);

    // return_third returns r2. With parameter_count 2 the third supplied
    // argument (999) must not be copied into r2: the frame register keeps
    // its zeroed None value.
    summary = vm.run();
    CHECK(summary.result == VmResult::Completed);
    CHECK(vm.last_return_value().type == ValueType::None);

    // Supplying fewer args than parameters leaves the missing parameter
    // register at its zeroed None value: return_second (r1) sees no second
    // argument when only one is supplied...
    const Value one[] = {Value::integer(5)};
    REQUIRE(vm.begin_function(2, one, 1));
    CHECK(vm.current_chunk() == 2);
    CHECK(vm.current_pc() == 3);
    summary = vm.run();
    CHECK(summary.result == VmResult::Completed);
    CHECK(vm.last_return_value().type == ValueType::None);

    // ...and sees the second argument when both are supplied.
    const Value two[] = {Value::integer(5), Value::integer(7)};
    REQUIRE(vm.begin_function(2, two, 2));
    summary = vm.run();
    CHECK(summary.result == VmResult::Completed);
    CHECK(vm.last_return_value().type == ValueType::Int);
    CHECK(vm.last_return_value().as_int() == 7);

    // No arguments at all: both parameter registers stay None.
    REQUIRE(vm.begin_function(2, nullptr, 0));
    summary = vm.run();
    CHECK(summary.result == VmResult::Completed);
    CHECK(vm.last_return_value().type == ValueType::None);
}

TEST_CASE(blueprint_vm_current_chunk_and_clear_frames) {
    VM vm = make_vm_frame_probe_vm();
    const Value two[] = {Value::integer(20), Value::integer(22)};

    // With no frame pushed, both accessors read 0 whether or not a program
    // is bound.
    CHECK(vm.frame_count() == 0);
    CHECK(vm.current_chunk() == 0);
    CHECK(vm.current_pc() == 0);
    VM unbound(3);
    CHECK(unbound.current_chunk() == 0);
    CHECK(unbound.current_pc() == 0);

    // Entering the caller chunk (index 4, begin 5) reports that chunk/pc.
    REQUIRE(vm.begin_function(4, two, 2));
    CHECK(vm.frame_count() == 1);
    CHECK(vm.current_chunk() == 4);
    CHECK(vm.current_pc() == 5);
    CHECK(vm.frame_info(0).name == "caller");
    CHECK(vm.frame_info(9).chunk == 0);
    CHECK(vm.frame_info(9).name.empty());

    // clear_frames drops the live frame; a second clear is a no-op. Running
    // with no frame reports NoEntry.
    vm.clear_frames();
    CHECK(vm.frame_count() == 0);
    CHECK(vm.current_chunk() == 0);
    CHECK(vm.current_pc() == 0);
    vm.clear_frames();
    CHECK(vm.frame_count() == 0);
    CHECK(vm.current_chunk() == 0);
    CHECK(vm.run().result == VmResult::NoEntry);

    // Re-entry after a clear starts again at the chunk begin with fresh
    // arguments, discarding the cleared frame entirely.
    REQUIRE(vm.begin_function(2, two, 2));
    CHECK(vm.current_chunk() == 2);
    CHECK(vm.current_pc() == 3);
    vm.clear_frames();
    REQUIRE(vm.begin_function(2, two, 2));
    CHECK(vm.frame_count() == 1);
    CHECK(vm.current_pc() == 3);
    const VmSummary summary = vm.run();
    CHECK(summary.result == VmResult::Completed);
    CHECK(vm.last_return_value().as_int() == 22);
}

TEST_CASE(blueprint_vm_current_chunk_tracks_nested_frame) {
    VM vm = make_vm_frame_probe_vm();
    const Value two[] = {Value::integer(20), Value::integer(22)};
    REQUIRE(vm.begin_function(4, two, 2));

    // The hook runs before every instruction, so it records the top frame:
    // caller(4) at its CallGraph, then sum_args(1) while it executes, then
    // caller(4) again after the callee returns.
    struct Seen {
        u32 chunk = 0;
        u32 pc = 0;
    };
    std::vector<Seen> seen;
    const VmSummary summary = vm.run([&seen](const VM& running) {
        seen.push_back(Seen{running.current_chunk(), running.current_pc()});
        return false;
    });
    CHECK(summary.result == VmResult::Completed);
    CHECK(vm.last_return_value().type == ValueType::Int);
    CHECK(vm.last_return_value().as_int() == 42);
    REQUIRE(seen.size() == 4);
    CHECK(seen[0].chunk == 4);
    CHECK(seen[0].pc == 5);
    CHECK(seen[1].chunk == 1);
    CHECK(seen[1].pc == 1);
    CHECK(seen[2].chunk == 1);
    CHECK(seen[2].pc == 2);
    CHECK(seen[3].chunk == 4);
    CHECK(seen[3].pc == 6);
    CHECK(vm.frame_count() == 0);
    CHECK(vm.current_chunk() == 0);
    CHECK(vm.current_pc() == 0);
}

TEST_CASE(blueprint_graph_add_compare_pin_contract) {
    Graph graph;
    Node& cmp = add_compare(graph, CompareOp::GreaterEqual, PinType::Float, 123.5f, -40.0f);
    CHECK(graph.nodes.size() == 1);
    CHECK(cmp.kind == NodeKind::Compare);
    CHECK(cmp.compare_op == CompareOp::GreaterEqual);
    CHECK(cmp.name == "greater_equal");
    CHECK(cmp.pure);
    CHECK(cmp.x == 123.5f);
    CHECK(cmp.y == -40.0f);
    CHECK(cmp.id != kInvalidGuid);

    // Pins in order: required Float inputs a/b defaulting to zero, then a
    // Bool result output whose default is the Bool zero (add_pin substitutes
    // the zero of the pin type for a None default on a non-exec pin).
    REQUIRE(cmp.pins.size() == 3);
    const Pin& a = cmp.pins[0];
    CHECK(a.name == "a");
    CHECK(a.type == PinType::Float);
    CHECK(a.direction == PinDirection::Input);
    CHECK(a.required);
    CHECK(a.node == cmp.id);
    CHECK(a.id != kInvalidGuid);
    CHECK(a.id != cmp.id);
    CHECK(a.default_value.type == ValueType::Float);
    CHECK(a.default_value.number == 0.0);
    const Pin& b = cmp.pins[1];
    CHECK(b.name == "b");
    CHECK(b.type == PinType::Float);
    CHECK(b.direction == PinDirection::Input);
    CHECK(b.required);
    CHECK(b.node == cmp.id);
    CHECK(b.id != a.id);
    CHECK(b.default_value.type == ValueType::Float);
    CHECK(b.default_value.number == 0.0);
    const Pin& result = cmp.pins[2];
    CHECK(result.name == "result");
    CHECK(result.type == PinType::Bool);
    CHECK(result.direction == PinDirection::Output);
    CHECK(!result.required);
    CHECK(result.node == cmp.id);
    CHECK(result.id != a.id);
    CHECK(result.id != b.id);
    CHECK(result.default_value.type == ValueType::Bool);
    CHECK(!result.default_value.boolean);

    // The operand zero follows the operand type: Int zero is the int 0...
    Node& equal = add_compare(graph, CompareOp::Equal, PinType::Int, 0.0f, 0.0f);
    CHECK(equal.name == "equal");
    CHECK(equal.id != cmp.id);
    REQUIRE(equal.pins.size() == 3);
    CHECK(equal.pins[0].type == PinType::Int);
    CHECK(equal.pins[0].default_value.type == ValueType::Int);
    CHECK(equal.pins[0].default_value.integer == 0);
    CHECK(equal.pins[1].default_value.integer == 0);
    CHECK(equal.pins[2].type == PinType::Bool);

    // ...Bool zero is false...
    Node& less = add_compare(graph, CompareOp::Less, PinType::Bool, 0.0f, 0.0f);
    CHECK(less.name == "less");
    REQUIRE(less.pins.size() == 3);
    CHECK(less.pins[0].default_value.type == ValueType::Bool);
    CHECK(!less.pins[0].default_value.boolean);

    // ...and String zero is the empty string.
    Node& not_equal = add_compare(graph, CompareOp::NotEqual, PinType::String, 0.0f, 0.0f);
    CHECK(not_equal.name == "not_equal");
    REQUIRE(not_equal.pins.size() == 3);
    CHECK(not_equal.pins[0].type == PinType::String);
    CHECK(not_equal.pins[0].default_value.type == ValueType::String);
    CHECK(not_equal.pins[0].default_value.string.empty());
    CHECK(not_equal.pins[1].default_value.string.empty());
}

TEST_CASE(blueprint_graph_add_variable_get_pin_contract) {
    Graph graph;
    Variable& health = add_variable(graph, "Health", ValueType::Float);
    Node& get = add_variable_get(graph, health.id, 10.0f, 20.0f);
    CHECK(graph.nodes.size() == 1);
    CHECK(get.kind == NodeKind::VariableGet);
    CHECK(get.variable == health.id);
    CHECK(get.pure);
    CHECK(get.name == "Health");
    CHECK(get.x == 10.0f);
    CHECK(get.y == 20.0f);
    CHECK(get.id != kInvalidGuid);

    // A single pure output pin whose type mirrors the variable type, with
    // the zero of that type as its default (add_pin's None-default rule).
    REQUIRE(get.pins.size() == 1);
    const Pin& value = get.pins[0];
    CHECK(value.name == "value");
    CHECK(value.type == PinType::Float);
    CHECK(value.direction == PinDirection::Output);
    CHECK(!value.required);
    CHECK(value.node == get.id);
    CHECK(value.id != kInvalidGuid);
    CHECK(value.id != get.id);
    CHECK(value.default_value.type == ValueType::Float);
    CHECK(value.default_value.number == 0.0);

    // A String variable maps to a String pin defaulting to the empty string.
    Variable& title = add_variable(graph, "Title", ValueType::String);
    Node& get_title = add_variable_get(graph, title.id, 0.0f, 0.0f);
    CHECK(get_title.name == "Title");
    REQUIRE(get_title.pins.size() == 1);
    CHECK(get_title.pins[0].type == PinType::String);
    CHECK(get_title.pins[0].default_value.type == ValueType::String);
    CHECK(get_title.pins[0].default_value.string.empty());

    // Unknown variable: the node keeps the passed guid, falls back to the
    // name "Get" and an Int output pin defaulting to int 0.
    Node& missing = add_variable_get(graph, 9999, 0.0f, 0.0f);
    CHECK(missing.kind == NodeKind::VariableGet);
    CHECK(missing.variable == 9999);
    CHECK(missing.pure);
    CHECK(missing.name == "Get");
    CHECK(missing.id != get.id);
    REQUIRE(missing.pins.size() == 1);
    CHECK(missing.pins[0].name == "value");
    CHECK(missing.pins[0].type == PinType::Int);
    CHECK(missing.pins[0].direction == PinDirection::Output);
    CHECK(missing.pins[0].default_value.type == ValueType::Int);
    CHECK(missing.pins[0].default_value.integer == 0);
}

TEST_CASE(blueprint_value_truthy_table) {
    // None is always false.
    CHECK(!Value::none().truthy());
    CHECK(!Value{}.truthy());
    // Bool/Int read the integer payload: only zero is false.
    CHECK(!Value::boolean(false).truthy());
    CHECK(Value::boolean(true).truthy());
    CHECK(!Value::integer(0).truthy());
    CHECK(Value::integer(1).truthy());
    CHECK(Value::integer(-1).truthy());
    CHECK(Value::integer(42).truthy());
    // Float compares against 0.0: -0.0 equals 0.0, so it is false too.
    CHECK(!Value::real(0.0).truthy());
    CHECK(!Value::real(-0.0).truthy());
    CHECK(Value::real(0.5).truthy());
    CHECK(Value::real(-1.25).truthy());
    CHECK(Value::real(1e-300).truthy());
    // A String value carries only a pool index, never text: index 0 (and any
    // out-of-pool index) is still truthy because the type is String.
    CHECK(Value::string(0).truthy());
    CHECK(Value::string(999).truthy());
}

TEST_CASE(blueprint_event_payload_types_and_names_by_kind) {
    // Hand table from the Types.h contract: Tick carries DeltaSeconds
    // (Float), Interact/Trigger carry an entity handle (Int), Timer carries
    // elapsed seconds (Float); BeginPlay and Custom carry no payload.
    struct PayloadCase {
        EventKind kind;
        std::vector<ValueType> types;
        const char* first_name;
    };
    const PayloadCase cases[] = {
        {EventKind::BeginPlay, {}, ""},
        {EventKind::Tick, {ValueType::Float}, "DeltaSeconds"},
        {EventKind::Interact, {ValueType::Int}, "Instigator"},
        {EventKind::TriggerEnter, {ValueType::Int}, "OtherEntity"},
        {EventKind::TriggerExit, {ValueType::Int}, "OtherEntity"},
        {EventKind::Timer, {ValueType::Float}, "Elapsed"},
        {EventKind::Custom, {}, ""},
        {EventKind::Count, {}, ""},
    };
    for (const PayloadCase& c : cases) {
        CHECK(event_payload_types(c.kind) == c.types);
        CHECK(std::string(event_payload_name(c.kind, 0)) == c.first_name);
        // The first index past the declared arity (and any larger index)
        // has no name.
        CHECK(std::string(event_payload_name(c.kind, c.types.size())).empty());
        CHECK(std::string(event_payload_name(c.kind, 99)).empty());
    }
}

// --- Lookup cluster: Graph pin/variable/node/link queries, Program chunk and
// pool queries, and log_diagnostics routing. Oracles are the header/impl
// contracts: Graph lookups are GUID-keyed linear scans (Graph.cpp:13-88),
// Program queries skip non-event chunks and bound-check pool/node indices
// (VM.cpp:198-218), and log_diagnostics maps severity to log level with an
// optional "node <id>: " prefix (Graph.cpp:468-485).

TEST_CASE(blueprint_graph_find_pin_by_guid_and_node_pin_by_name_direction) {
    Graph graph;
    Variable& health = add_variable(graph, "Health", ValueType::Float, Literal::of_float(2.5));
    Variable& title = add_variable(graph, "Title", ValueType::String);
    Node& cmp = add_compare(graph, CompareOp::GreaterEqual, PinType::Float, 0.0f, 0.0f);
    Node& equal = add_compare(graph, CompareOp::Equal, PinType::Int, 0.0f, 100.0f);
    Node& get_health = add_variable_get(graph, health.id, 0.0f, 200.0f);
    Node& get_title = add_variable_get(graph, title.id, 0.0f, 300.0f);

    const Pin* a = node_pin(cmp, "a", PinDirection::Input);
    const Pin* result = node_pin(cmp, "result", PinDirection::Output);
    const Pin* health_value = node_pin(get_health, "value", PinDirection::Output);
    const Pin* title_value = node_pin(get_title, "value", PinDirection::Output);
    REQUIRE(a != nullptr);
    REQUIRE(result != nullptr);
    REQUIRE(health_value != nullptr);
    REQUIRE(title_value != nullptr);

    // find_pin(id) returns the pin object itself, on both the mutable and the
    // const overload, for pins declared on different nodes.
    CHECK(graph.find_pin(a->id) == a);
    CHECK(graph.find_pin(result->id) == result);
    CHECK(graph.find_pin(health_value->id) == health_value);
    CHECK(graph.find_pin(title_value->id) == title_value);
    const Graph& const_graph = graph;
    CHECK(const_graph.find_pin(a->id) == a);
    CHECK(const_graph.find_pin(title_value->id) == title_value);

    // The returned pin carries the factory contract: name, type, direction,
    // owner node and required flag all belong to the pin that was asked for.
    const Pin* found_a = graph.find_pin(a->id);
    REQUIRE(found_a != nullptr);
    CHECK(found_a->name == "a");
    CHECK(found_a->type == PinType::Float);
    CHECK(found_a->direction == PinDirection::Input);
    CHECK(found_a->required);
    CHECK(found_a->node == cmp.id);
    const Pin* found_result = graph.find_pin(result->id);
    REQUIRE(found_result != nullptr);
    CHECK(found_result->name == "result");
    CHECK(found_result->type == PinType::Bool);
    CHECK(found_result->direction == PinDirection::Output);
    CHECK(!found_result->required);
    CHECK(found_result->node == cmp.id);
    const Pin* found_health = graph.find_pin(health_value->id);
    REQUIRE(found_health != nullptr);
    CHECK(found_health->name == "value");
    CHECK(found_health->type == PinType::Float);
    CHECK(found_health->direction == PinDirection::Output);
    CHECK(found_health->node == get_health.id);
    const Pin* found_title = graph.find_pin(title_value->id);
    REQUIRE(found_title != nullptr);
    CHECK(found_title->type == PinType::String);
    CHECK(found_title->node == get_title.id);

    // Two pins sharing the name "a" on different nodes are distinguished by
    // GUID: the Int compare's "a" resolves to that node, not to the Float one.
    const Pin* equal_a = node_pin(equal, "a", PinDirection::Input);
    REQUIRE(equal_a != nullptr);
    CHECK(equal_a->id != a->id);
    const Pin* found_equal_a = graph.find_pin(equal_a->id);
    REQUIRE(found_equal_a != nullptr);
    CHECK(found_equal_a->type == PinType::Int);
    CHECK(found_equal_a->node == equal.id);

    // No pin has the invalid GUID, an unallocated GUID, a node GUID or a
    // variable GUID, so all of those miss on both overloads.
    CHECK(graph.find_pin(kInvalidGuid) == nullptr);
    CHECK(graph.find_pin(9999) == nullptr);
    CHECK(graph.find_pin(cmp.id) == nullptr);
    CHECK(graph.find_pin(health.id) == nullptr);
    CHECK(const_graph.find_pin(kInvalidGuid) == nullptr);
    CHECK(const_graph.find_pin(9999) == nullptr);

    // node_pin matches on (name, direction) together: the right name with the
    // wrong direction, or a name the node does not declare, misses.
    CHECK(node_pin(cmp, "a", PinDirection::Output) == nullptr);
    CHECK(node_pin(cmp, "result", PinDirection::Input) == nullptr);
    CHECK(node_pin(cmp, "missing", PinDirection::Input) == nullptr);
    const Node& const_cmp = cmp;
    CHECK(node_pin(const_cmp, "result", PinDirection::Output) == result);
    CHECK(node_pin(const_cmp, "result", PinDirection::Input) == nullptr);
    CHECK(node_pin(const_cmp, "missing", PinDirection::Output) == nullptr);
}

TEST_CASE(blueprint_graph_find_variable_and_find_node_by_guid) {
    Graph graph;
    Variable& gold = add_variable(graph, "Gold", ValueType::Int, Literal::of_int(3));
    Variable& score = add_variable(graph, "Score", ValueType::Float);
    Node& cmp = add_compare(graph, CompareOp::Equal, PinType::Int, 10.0f, 20.0f);
    Node& get_gold = add_variable_get(graph, gold.id, 30.0f, 40.0f);
    const Pin* gold_value = node_pin(get_gold, "value", PinDirection::Output);
    REQUIRE(gold_value != nullptr);

    // find_variable is GUID-keyed (there is no by-name overload in Graph.h):
    // the hit is the variable carrying that GUID, with its declared name,
    // type and default.
    Variable* found_gold = graph.find_variable(gold.id);
    REQUIRE(found_gold != nullptr);
    CHECK(found_gold == &gold);
    CHECK(found_gold->id == gold.id);
    CHECK(found_gold->name == "Gold");
    CHECK(found_gold->type == ValueType::Int);
    CHECK(found_gold->default_value.type == ValueType::Int);
    CHECK(found_gold->default_value.integer == 3);
    Variable* found_score = graph.find_variable(score.id);
    REQUIRE(found_score != nullptr);
    CHECK(found_score == &score);
    CHECK(found_score->name == "Score");
    CHECK(found_score->type == ValueType::Float);
    CHECK(found_score->default_value.type == ValueType::Float);
    CHECK(found_score->default_value.number == 0.0);
    CHECK(found_gold != found_score);

    const Graph& const_graph = graph;
    CHECK(const_graph.find_variable(gold.id) == &gold);
    CHECK(const_graph.find_variable(score.id) == &score);

    CHECK(graph.find_variable(kInvalidGuid) == nullptr);
    CHECK(graph.find_variable(9999) == nullptr);
    CHECK(graph.find_variable(cmp.id) == nullptr);
    CHECK(graph.find_variable(gold_value->id) == nullptr);
    CHECK(const_graph.find_variable(9999) == nullptr);

    // Graph::find_node(Guid) is the member lookup, distinct from the file-local
    // find_node(Graph&, NodeKind, x) helper above used by the debugger tests.
    Node* found_cmp = graph.find_node(cmp.id);
    REQUIRE(found_cmp != nullptr);
    CHECK(found_cmp == &cmp);
    CHECK(found_cmp->kind == NodeKind::Compare);
    CHECK(found_cmp->name == "equal");
    Node* found_get = graph.find_node(get_gold.id);
    REQUIRE(found_get != nullptr);
    CHECK(found_get == &get_gold);
    CHECK(found_get->kind == NodeKind::VariableGet);
    CHECK(found_get->variable == gold.id);
    CHECK(const_graph.find_node(cmp.id) == &cmp);
    CHECK(const_graph.find_node(get_gold.id) == &get_gold);

    CHECK(graph.find_node(kInvalidGuid) == nullptr);
    CHECK(graph.find_node(9999) == nullptr);
    CHECK(graph.find_node(gold.id) == nullptr);
    CHECK(graph.find_node(gold_value->id) == nullptr);
    CHECK(const_graph.find_node(9999) == nullptr);
}

TEST_CASE(blueprint_graph_link_to_links_from_and_input_source) {
    Graph graph;
    Variable& gold = add_variable(graph, "Gold", ValueType::Int, Literal::of_int(3));
    Node& get = add_variable_get(graph, gold.id, 0.0f, 0.0f);
    Node& cmp = add_compare(graph, CompareOp::Greater, PinType::Int, 200.0f, 0.0f);
    Node& arith = add_arithmetic(graph, ArithmeticOp::Add, PinType::Int, 200.0f, 200.0f);
    Node& lit = add_literal(graph, Literal::of_int(0), 0.0f, 400.0f);
    Node& lit2 = add_literal(graph, Literal::of_int(1), 0.0f, 500.0f);
    Node& branch = add_branch(graph, 400.0f, 0.0f);
    Node& call_a = add_call(graph, "door.open", {}, PinType::Exec, false, 600.0f, 0.0f);
    Node& call_b = add_call(graph, "door.closed", {}, PinType::Exec, false, 600.0f, 200.0f);
    Node& setter = add_variable_set(graph, gold.id, 800.0f, 0.0f);

    const Pin* get_value = node_pin(get, "value", PinDirection::Output);
    const Pin* cmp_a = node_pin(cmp, "a", PinDirection::Input);
    const Pin* cmp_b = node_pin(cmp, "b", PinDirection::Input);
    const Pin* arith_a = node_pin(arith, "a", PinDirection::Input);
    const Pin* lit_value = node_pin(lit, "value", PinDirection::Output);
    const Pin* lit2_value = node_pin(lit2, "value", PinDirection::Output);
    const Pin* branch_true = node_pin(branch, "true", PinDirection::Output);
    const Pin* branch_false = node_pin(branch, "false", PinDirection::Output);
    const Pin* call_a_exec = node_pin(call_a, "exec", PinDirection::Input);
    const Pin* call_b_exec = node_pin(call_b, "exec", PinDirection::Input);
    const Pin* arith_result = node_pin(arith, "result", PinDirection::Output);
    const Pin* setter_value = node_pin(setter, "value", PinDirection::Input);
    REQUIRE(get_value != nullptr && cmp_a != nullptr && cmp_b != nullptr);
    REQUIRE(arith_a != nullptr && lit_value != nullptr && lit2_value != nullptr);
    REQUIRE(branch_true != nullptr && branch_false != nullptr);
    REQUIRE(call_a_exec != nullptr && call_b_exec != nullptr);
    REQUIRE(arith_result != nullptr && setter_value != nullptr);

    // Fan-out from one value output to two inputs on different nodes:
    // link_to resolves each input's single incoming edge, links_from lists
    // both edges in connect order, and input_source is the feeding pin.
    CHECK(graph.connect(get_value->id, cmp_a->id));
    CHECK(graph.connect(get_value->id, arith_a->id));
    const Link* to_cmp_a = graph.link_to(cmp_a->id);
    REQUIRE(to_cmp_a != nullptr);
    CHECK(to_cmp_a->from_pin == get_value->id);
    CHECK(to_cmp_a->to_pin == cmp_a->id);
    CHECK(to_cmp_a->id != kInvalidGuid);
    const Link* to_arith_a = graph.link_to(arith_a->id);
    REQUIRE(to_arith_a != nullptr);
    CHECK(to_arith_a->from_pin == get_value->id);
    CHECK(to_arith_a->to_pin == arith_a->id);
    CHECK(to_arith_a->id != to_cmp_a->id);
    const std::vector<const Link*> from_get = graph.links_from(get_value->id);
    REQUIRE(from_get.size() == 2);
    CHECK(from_get[0]->to_pin == cmp_a->id);
    CHECK(from_get[1]->to_pin == arith_a->id);
    CHECK(from_get[0]->from_pin == get_value->id);
    CHECK(from_get[1]->from_pin == get_value->id);
    CHECK(graph.input_source(cmp_a->id) == get_value);
    CHECK(graph.input_source(arith_a->id) == get_value);

    // A single-edge output reports exactly one link.
    CHECK(graph.connect(lit_value->id, cmp_b->id));
    const std::vector<const Link*> from_lit = graph.links_from(lit_value->id);
    REQUIRE(from_lit.size() == 1);
    CHECK(from_lit[0]->to_pin == cmp_b->id);
    const Link* to_cmp_b = graph.link_to(cmp_b->id);
    REQUIRE(to_cmp_b != nullptr);
    CHECK(to_cmp_b->from_pin == lit_value->id);
    CHECK(graph.input_source(cmp_b->id) == lit_value);

    // Unconnected pins and wrong-end/missing GUID queries are empty/null:
    // setter.value has no incoming link, arith.result and branch.false have
    // no outgoing link, an output pin is never a link target here, and an
    // input pin is never a link source here.
    CHECK(graph.link_to(setter_value->id) == nullptr);
    CHECK(graph.input_source(setter_value->id) == nullptr);
    CHECK(graph.links_from(arith_result->id).empty());
    CHECK(graph.links_from(branch_false->id).empty());
    CHECK(graph.link_to(get_value->id) == nullptr);
    CHECK(graph.input_source(get_value->id) == nullptr);
    CHECK(graph.links_from(cmp_a->id).empty());
    CHECK(graph.link_to(kInvalidGuid) == nullptr);
    CHECK(graph.link_to(9999) == nullptr);
    CHECK(graph.links_from(kInvalidGuid).empty());
    CHECK(graph.links_from(9999).empty());
    CHECK(graph.input_source(kInvalidGuid) == nullptr);
    CHECK(graph.input_source(9999) == nullptr);

    // Exec fan-out follows the same edge rules as value fan-out.
    CHECK(graph.connect(branch_true->id, call_a_exec->id));
    CHECK(graph.connect(branch_true->id, call_b_exec->id));
    const std::vector<const Link*> from_branch = graph.links_from(branch_true->id);
    REQUIRE(from_branch.size() == 2);
    CHECK(from_branch[0]->to_pin == call_a_exec->id);
    CHECK(from_branch[1]->to_pin == call_b_exec->id);
    const Link* to_call_b = graph.link_to(call_b_exec->id);
    REQUIRE(to_call_b != nullptr);
    CHECK(to_call_b->from_pin == branch_true->id);
    CHECK(graph.input_source(call_b_exec->id) == branch_true);

    // Reconnecting an input replaces its previous link (Graph.h connect
    // contract): link_to/input_source move to the new source, the old source
    // loses that edge, and the graph holds no duplicate for the input.
    CHECK(graph.connect(lit2_value->id, cmp_a->id));
    const Link* replaced = graph.link_to(cmp_a->id);
    REQUIRE(replaced != nullptr);
    CHECK(replaced->from_pin == lit2_value->id);
    CHECK(replaced->to_pin == cmp_a->id);
    CHECK(graph.input_source(cmp_a->id) == lit2_value);
    const std::vector<const Link*> from_get_after = graph.links_from(get_value->id);
    REQUIRE(from_get_after.size() == 1);
    CHECK(from_get_after[0]->to_pin == arith_a->id);
    const std::vector<const Link*> from_lit2 = graph.links_from(lit2_value->id);
    REQUIRE(from_lit2.size() == 1);
    CHECK(from_lit2[0]->to_pin == cmp_a->id);
    CHECK(graph.links.size() == 5);
}

TEST_CASE(blueprint_program_find_event_matches_kind_custom_and_skips_non_events) {
    // Hand-built Program in the make_vm_frame_probe_vm shape. Non-event
    // (function) chunks deliberately sit in front of the real event chunks
    // and carry event kinds of their own, so a lookup that ignored
    // Chunk::is_event would return the decoy instead of the event.
    auto program = std::make_shared<Program>();
    program->name = "lookup_probe";
    const auto add_chunk = [&program](const char* chunk_name, bool is_event, EventKind kind,
                                      const char* custom_name) {
        Chunk chunk;
        chunk.name = chunk_name;
        chunk.is_event = is_event;
        chunk.event_kind = kind;
        chunk.custom_name = custom_name;
        program->chunks.push_back(std::move(chunk));
    };
    add_chunk("fn_begin_play_kind", false, EventKind::BeginPlay, "");
    add_chunk("begin_play", true, EventKind::BeginPlay, "");
    add_chunk("fn_tick_kind", false, EventKind::Tick, "");
    add_chunk("tick", true, EventKind::Tick, "");
    add_chunk("on_used", true, EventKind::Custom, "OnUsed");
    add_chunk("on_opened", true, EventKind::Custom, "OnOpened");
    add_chunk("begin_play_again", true, EventKind::BeginPlay, "");
    REQUIRE(program->chunks.size() == 7);

    // Kind match returns the first event chunk of that kind, never the
    // preceding non-event chunk carrying the same kind.
    const Chunk* begin_play = program->find_event(EventKind::BeginPlay, "");
    REQUIRE(begin_play != nullptr);
    CHECK(begin_play == &program->chunks[1]);
    CHECK(begin_play->name == "begin_play");
    CHECK(begin_play->is_event);
    CHECK(begin_play->event_kind == EventKind::BeginPlay);
    const Chunk* tick = program->find_event(EventKind::Tick, "");
    REQUIRE(tick != nullptr);
    CHECK(tick == &program->chunks[3]);
    CHECK(tick->name == "tick");
    CHECK(tick->event_kind == EventKind::Tick);

    // For non-Custom kinds the custom argument is not consulted.
    CHECK(program->find_event(EventKind::BeginPlay, "ignored") == begin_play);
    CHECK(program->find_event(EventKind::Tick, "OnUsed") == tick);

    // Custom events must match both the kind and the custom name.
    const Chunk* on_used = program->find_event(EventKind::Custom, "OnUsed");
    REQUIRE(on_used != nullptr);
    CHECK(on_used == &program->chunks[4]);
    CHECK(on_used->custom_name == "OnUsed");
    const Chunk* on_opened = program->find_event(EventKind::Custom, "OnOpened");
    REQUIRE(on_opened != nullptr);
    CHECK(on_opened == &program->chunks[5]);
    CHECK(on_opened->custom_name == "OnOpened");
    CHECK(program->find_event(EventKind::Custom, "Missing") == nullptr);
    CHECK(program->find_event(EventKind::Custom, "") == nullptr);
    CHECK(program->find_event(EventKind::Custom, "begin_play") == nullptr);

    // Kinds with no event chunk miss, as does every lookup on an empty
    // program.
    CHECK(program->find_event(EventKind::Interact, "") == nullptr);
    CHECK(program->find_event(EventKind::TriggerEnter, "") == nullptr);
    CHECK(program->find_event(EventKind::Timer, "") == nullptr);
    CHECK(program->find_event(EventKind::Count, "") == nullptr);
    const Program empty;
    CHECK(empty.find_event(EventKind::BeginPlay, "") == nullptr);
    CHECK(empty.find_event(EventKind::Custom, "OnUsed") == nullptr);
}

TEST_CASE(blueprint_program_node_guid_and_string_at_bounds) {
    auto program = std::make_shared<Program>();
    program->name = "pool_probe";
    program->node_guids = {7001, 7002, 7003};
    program->strings = {"", "alpha", "door.open"};

    // node_guid(i) is node_guids[i] inside the table...
    CHECK(program->node_guid(0) == 7001);
    CHECK(program->node_guid(1) == 7002);
    CHECK(program->node_guid(2) == 7003);
    // ...and the invalid GUID at or past the end, including extreme indices.
    CHECK(program->node_guid(3) == kInvalidGuid);
    CHECK(program->node_guid(999) == kInvalidGuid);
    CHECK(program->node_guid(std::numeric_limits<u32>::max()) == kInvalidGuid);

    // string_at(i) is the pool entry itself inside the table (index 0 is a
    // real, empty pool entry)...
    CHECK(program->string_at(0) == "");
    CHECK(program->string_at(1) == "alpha");
    CHECK(program->string_at(2) == "door.open");
    CHECK(&program->string_at(1) == &program->strings[1]);
    CHECK(&program->string_at(2) == &program->strings[2]);
    // ...and a shared empty string past the end instead of indexing the pool.
    CHECK(program->string_at(3).empty());
    CHECK(program->string_at(999).empty());
    CHECK(program->string_at(std::numeric_limits<u32>::max()).empty());
    CHECK(&program->string_at(3) == &program->string_at(999));

    // An empty program answers both queries with the empty sentinel.
    const Program empty;
    CHECK(empty.node_guid(0) == kInvalidGuid);
    CHECK(empty.node_guid(1) == kInvalidGuid);
    CHECK(empty.string_at(0).empty());
    CHECK(empty.string_at(42).empty());
}

namespace {

// RAII log-sink capture in the NavLogCapture shape (tests/unit/navigation/
// test_navmesh_link_span.cpp): forces Trace so no severity is gated out by a
// previous test's level, filters on the one category under test, and removes
// the sink plus restores the level on destruction.
struct DiagnosticLogCapture {
    struct Entry {
        LogLevel level = LogLevel::Off;
        std::string category;
        std::string message;
    };

    DiagnosticLogCapture() : previous_level_(log_level()) {
        log_set_level(LogLevel::Trace);
        log_add_sink(&DiagnosticLogCapture::on_log, this);
    }
    ~DiagnosticLogCapture() {
        log_remove_sink(&DiagnosticLogCapture::on_log);
        log_set_level(previous_level_);
    }
    DiagnosticLogCapture(const DiagnosticLogCapture&) = delete;
    DiagnosticLogCapture& operator=(const DiagnosticLogCapture&) = delete;

    void reset() { entries.clear(); }

    std::vector<Entry> entries;

private:
    static void on_log(LogLevel level, std::string_view category, std::string_view message,
                       void* user) {
        if (category != "blueprint.lookup_test") {
            return;
        }
        auto* self = static_cast<DiagnosticLogCapture*>(user);
        self->entries.push_back(Entry{level, std::string(category), std::string(message)});
    }

    LogLevel previous_level_;
};

} // namespace

TEST_CASE(blueprint_log_diagnostics_routes_severity_prefix_and_category) {
    Diagnostic info;
    info.severity = DiagnosticSeverity::Info;
    info.node = kInvalidGuid;
    info.pin = kInvalidGuid;
    info.message = "lookup info";
    Diagnostic warning;
    warning.severity = DiagnosticSeverity::Warning;
    warning.node = 4242;
    warning.pin = kInvalidGuid;
    warning.message = "lookup warning";
    Diagnostic error;
    error.severity = DiagnosticSeverity::Error;
    error.node = 77;
    error.pin = 5;
    error.message = "lookup error";
    const std::vector<Diagnostic> diagnostics = {info, warning, error};

    DiagnosticLogCapture logs;
    log_diagnostics("blueprint.lookup_test", diagnostics);

    // One line per diagnostic, in order, under the caller's category:
    // severity maps Info/Warning/Error onto the log levels, a null node
    // prints the bare message, and any other node id prefixes "node <id>: "
    // (the pin field never appears in the line).
    REQUIRE(logs.entries.size() == 3);
    CHECK(logs.entries[0].level == LogLevel::Info);
    CHECK(logs.entries[0].category == "blueprint.lookup_test");
    CHECK(logs.entries[0].message == "lookup info");
    CHECK(logs.entries[1].level == LogLevel::Warn);
    CHECK(logs.entries[1].category == "blueprint.lookup_test");
    CHECK(logs.entries[1].message == "node 4242: lookup warning");
    CHECK(logs.entries[2].level == LogLevel::Error);
    CHECK(logs.entries[2].category == "blueprint.lookup_test");
    CHECK(logs.entries[2].message == "node 77: lookup error");

    // An empty diagnostic list logs nothing.
    logs.reset();
    log_diagnostics("blueprint.lookup_test", {});
    CHECK(logs.entries.empty());
}
