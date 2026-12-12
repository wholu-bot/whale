use crate::*;

fn function(
    name: &str,
    params: &[Type],
    locals: &[Type],
    ret: Type,
    code: &[Instruction],
) -> Function {
    Function {
        name: name.to_string(),
        parameters: params.to_vec(),
        local_types: locals.to_vec(),
        return_type: ret,
        code: code.to_vec(),
        lines: vec![1; code.len()],
    }
}

fn arithmetic_program() -> Program {
    Program {
        strings: vec![String::new(), "add".to_string()],
        functions: vec![function(
            "add",
            &[Type::I32, Type::I32],
            &[Type::I32, Type::I32],
            Type::I32,
            &[
                Instruction::new(Op::LoadLocal, 0),
                Instruction::new(Op::LoadLocal, 1),
                Instruction::new(Op::AddI32, 0),
                Instruction::new(Op::Return, 0),
            ],
        )],
    }
}

#[test]
fn verifier_rejects_bad_programs() {
    let program = arithmetic_program();
    assert!(verify_program(&program).is_ok());
    let mut no_return = program.clone();
    no_return.functions[0].code.pop();
    no_return.functions[0].lines.pop();
    assert!(verify_program(&no_return).is_err());
    let mut bad_string = program.clone();
    bad_string.strings[0] = "not empty".to_string();
    assert!(verify_program(&bad_string).is_err());
    let mut bad_jump = program.clone();
    bad_jump.functions[0].code[0] = Instruction::new(Op::Jump, 99);
    assert!(verify_program(&bad_jump).is_err());
}

#[test]
fn bytecode_round_trips_and_detects_corruption() {
    let program = arithmetic_program();
    let bytes = serialize_program(&program);
    let decoded = deserialize_program(&bytes).expect("round trip");
    assert_eq!(decoded.functions[0].code, program.functions[0].code);
    assert_eq!(serialize_program(&decoded), bytes);
    let mut broken = bytes.clone();
    *broken.last_mut().unwrap() ^= 0xFF;
    assert!(deserialize_program(&broken).is_err());
    assert!(deserialize_program(&bytes[..12]).is_err());
}

#[test]
fn disassembler_matches_cpp_layout_and_float_format() {
    let mut program = arithmetic_program();
    program.strings.push("host_x".to_string());
    program.functions[0].code = vec![
        Instruction::new(Op::LoadLocal, 0),
        Instruction::new(Op::CallHost, 2),
        Instruction::new(Op::PushF32, 0x3FC0_0000u32 as i32), // 1.5f
        Instruction::new(Op::PushF32, 0.1f32.to_bits() as i32),
        Instruction::new(Op::PushBool, 1),
        Instruction::new(Op::PushString, 1),
        Instruction::new(Op::Jump, 3),
        Instruction::new(Op::Return, 0),
    ];
    program.functions[0].lines = vec![4; program.functions[0].code.len()];

    let text = disassemble_program(&program);
    assert!(text.starts_with("; Elan bytecode v1: 3 string(s), 1 function(s)\n"));
    assert!(text.contains("fn add(i32, i32) -> i32 locals=2\n"));
    assert!(text.contains("load_local    #0\n"));
    assert!(text.contains("call_host     \"host_x\" (0 args)\n"));
    // %.9g of the widened f32 value: 1.5 stays short, 0.1f widens honestly.
    assert!(text.contains("push_f32      1.5\n"));
    assert!(text.contains("push_f32      0.100000001\n"));
    assert!(text.contains("push_bool     true\n"));
    assert!(text.contains("push_string   \"add\"\n"));
    assert!(text.contains("jump          -> 0003\n"));
    assert!(text.ends_with("return        \n\n"));
}

#[test]
fn validation_hash_ignores_line_values_and_return_type() {
    let program = arithmetic_program();
    let baseline = validation_input_hash(&program);

    let mut relined = program.clone();
    relined.functions[0].lines[0] = 999;
    assert_eq!(validation_input_hash(&relined), baseline);

    let mut retyped = program.clone();
    retyped.functions[0].return_type = Type::String;
    assert_eq!(validation_input_hash(&retyped), baseline);

    let mut moved = program.clone();
    moved.functions[0].code[0].imm = 1;
    assert_ne!(validation_input_hash(&moved), baseline);
}

#[test]
fn vm_runs_arithmetic_with_argument_checks() {
    let program = arithmetic_program();
    let hosts = HostRegistry::new();
    let result = run_program(
        &program,
        &hosts,
        "add",
        &[Value::i32(2), Value::i32(3)],
        VmLimits::default(),
    );
    assert!(result.ok(), "{}", result.error);
    assert_eq!(result.value.as_i32(), 5);
    assert_eq!(result.instructions, 4);

    let mismatch = run_program(
        &program,
        &hosts,
        "add",
        &[Value::i32(1)],
        VmLimits::default(),
    );
    assert_eq!(mismatch.status, RunStatus::ArgumentMismatch);
    let wrong_type = run_program(
        &program,
        &hosts,
        "add",
        &[Value::f32(1.0), Value::i32(3)],
        VmLimits::default(),
    );
    assert_eq!(wrong_type.status, RunStatus::ArgumentMismatch);
}

#[test]
fn vm_honours_conditional_jumps_and_budgets() {
    let program = Program {
        strings: vec![String::new(), "choose".to_string()],
        functions: vec![function(
            "choose",
            &[],
            &[],
            Type::I32,
            &[
                Instruction::new(Op::PushBool, 0),
                Instruction::new(Op::JumpIfFalse, 4),
                Instruction::new(Op::PushI32, 99),
                Instruction::new(Op::Return, 0),
                Instruction::new(Op::PushI32, 7),
                Instruction::new(Op::Return, 0),
            ],
        )],
    };
    let hosts = HostRegistry::new();
    let result = run_program(&program, &hosts, "choose", &[], VmLimits::default());
    assert!(result.ok(), "{}", result.error);
    assert_eq!(result.value.as_i32(), 7);

    let infinite = Program {
        strings: vec![String::new(), "spin".to_string()],
        functions: vec![function(
            "spin",
            &[],
            &[],
            Type::Unit,
            &[
                Instruction::new(Op::Jump, 0),
                Instruction::new(Op::Return, 0),
            ],
        )],
    };
    let result = run_program(
        &infinite,
        &hosts,
        "spin",
        &[],
        VmLimits {
            instruction_budget: 10,
            ..VmLimits::default()
        },
    );
    assert_eq!(result.status, RunStatus::BudgetExceeded);
    assert_eq!(result.instructions, 10);
}

#[test]
fn vm_calls_hosts_and_survives_registry_rebuild() {
    let hosts = HostRegistry::new();
    let registry = hosts.clone();
    assert!(
        hosts.add("twice", vec![Type::I32], Type::I32, move |_, arguments| {
            if registry.size() == 0 {
                return Err("registry cleared".to_string());
            }
            Ok(Value::i32(arguments[0].as_i32() * 2))
        },)
    );
    let mut program = Program {
        strings: vec![String::new(), "twice".to_string(), "main".to_string()],
        functions: vec![function(
            "main",
            &[],
            &[],
            Type::I32,
            &[
                Instruction::new(Op::PushI32, 21),
                Instruction::new(Op::CallHost, 1),
                Instruction::new(Op::Return, 0),
            ],
        )],
    };
    let mut call = program.functions[0].code[1];
    call.b = 1; // one argument
    program.functions[0].code[1] = call;
    let result = run_program(&program, &hosts, "main", &[], VmLimits::default());
    assert!(result.ok(), "{}", result.error);
    assert_eq!(result.value.as_i32(), 42);

    let rebuild = hosts.clone();
    let mut rebuild_program = program.clone();
    rebuild_program.strings.push("late".to_string());
    rebuild_program.functions[0].code[1].imm = 3; // "late" is pool index 3 after push
    assert!(
        hosts.add("late", vec![Type::I32], Type::I32, move |_, arguments| {
            rebuild.clear();
            Ok(Value::i32(arguments[0].as_i32()))
        },)
    );
    let result = run_program(&rebuild_program, &hosts, "main", &[], VmLimits::default());
    assert_eq!(result.status, RunStatus::RuntimeError);
    assert!(result.error.contains("host registry rebuilt"));
}

#[test]
fn call_depth_limit_is_enforced() {
    let program = Program {
        strings: vec![String::new(), "recurse".to_string()],
        functions: vec![function(
            "recurse",
            &[],
            &[],
            Type::Unit,
            &[
                Instruction::new(Op::Call, 0),
                Instruction::new(Op::Return, 0),
            ],
        )],
    };
    let hosts = HostRegistry::new();
    let result = run_program(
        &program,
        &hosts,
        "recurse",
        &[],
        VmLimits {
            call_depth: 2,
            ..VmLimits::default()
        },
    );
    assert_eq!(result.status, RunStatus::CallDepthExceeded);
}
