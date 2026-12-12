// Whale obfuscation pass plugin (LLVM New Pass Manager).
//
// Two opt-in transformations, enabled by default when the plugin is
// loaded and individually switchable with -mllvm -whale-sub / -whale-bcf:
//
//   SUB (instruction substitution): integer binary ops are rewritten
//   through Mixed Boolean-Arithmetic identities, e.g.
//       a + b  ->  (a ^ b) + 2 * (a & b)
//       a - b  ->  (a ^ b) - 2 * (~a & b)
//       a ^ b  ->  (a | b) - (a & b)
//       a & b  ->  (a | b) - (a ^ b)
//       a | b  ->  (a ^ b) + (a & b)
//   with a deterministic per-instruction choice among equivalent forms.
//
//   BCF-lite (bogus control flow): the entry block gains an opaque
//   diamond - a volatile-load predicate that is always true steers
//   through a junk block (which still performs a volatile store so it
//   cannot be optimized away) before merging back. Functions with any
//   exception-handling construct (invoke/landingpad/personality) are
//   skipped entirely, since restructuring their CFG by hand is unsafe.
//
// Registration happens at OptimizerLast, after the standard optimization
// pipeline, so later passes do not fold the transformations back.
//
// Build requirements: LLVM C++ headers + libs matching the host clang's
// LLVM major version (see CMakeLists.txt in this directory). Load with
// -fpass-plugin=<path/to/libwhale_obfpass> (link the whale_obfuscate
// INTERFACE target instead of spelling the flag yourself).

#include "llvm/ADT/Hashing.h"
#include "llvm/ADT/SmallVector.h"
#include "llvm/IR/Constants.h"
#include "llvm/IR/Function.h"
#include "llvm/IR/GlobalVariable.h"
#include "llvm/IR/IRBuilder.h"
#include "llvm/IR/Instructions.h"
#include "llvm/IR/Module.h"
#include "llvm/IR/PassManager.h"
#include "llvm/Passes/PassBuilder.h"
#include "llvm/Plugins/PassPlugin.h"
#include "llvm/Support/CommandLine.h"
#include "llvm/Transforms/Utils/BasicBlockUtils.h"

#include <cstdlib>

using namespace llvm;

namespace {

cl::opt<bool> WhaleSubEnable("whale-sub", cl::init(true),
                             cl::desc("Enable MBA instruction substitution"));
cl::opt<bool> WhaleBCFEnable("whale-bcf", cl::init(true),
                             cl::desc("Enable bogus control flow insertion"));

// Deterministic splitmix-style mixer for per-instruction choices.
uint64_t mix64(uint64_t x) {
  x += 0x9E3779B97F4A7C15ULL;
  x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ULL;
  x = (x ^ (x >> 27)) * 0x94D049BB133111EBULL;
  return x ^ (x >> 31);
}

bool hasEHConstructs(Function &F) {
  if (F.hasPersonalityFn()) {
    return true;
  }
  for (const BasicBlock &BB : F) {
    for (const Instruction &I : BB) {
      if (isa<InvokeInst>(I) || isa<LandingPadInst>(I) || isa<CallBrInst>(I) ||
          isa<ResumeInst>(I)) {
        return true;
      }
    }
  }
  return false;
}

// --- SUB: MBA instruction substitution --------------------------------------

struct WhaleSubPass : PassInfoMixin<WhaleSubPass> {
  PreservedAnalyses run(Function &F, FunctionAnalysisManager &) {
    if (F.hasFnAttribute(Attribute::OptimizeNone)) {
      return PreservedAnalyses::all();
    }
    bool changed = false;
    uint64_t salt = mix64(
        static_cast<uint64_t>(llvm::hash_value(F.getName())) + 0x9E3779B97F4A7C15ULL);

    SmallVector<Instruction *, 8> toErase;
    for (BasicBlock &BB : F) {
      for (Instruction &I : BB) {
        auto *BO = dyn_cast<BinaryOperator>(&I);
        if (BO == nullptr || !BO->getType()->isIntegerTy() ||
            isa<VectorType>(BO->getType())) {
          continue;
        }
        Type *Ty = BO->getType();
        Value *A = BO->getOperand(0);
        Value *B = BO->getOperand(1);
        IRBuilder<> Builder(BO);
        auto C = [&](uint64_t v) { return ConstantInt::get(Ty, v); };
        const bool variant = (mix64(salt++) & 1u) != 0;
        Value *Result = nullptr;
        switch (BO->getOpcode()) {
        case Instruction::Add:
          Result = variant ? Builder.CreateAdd(Builder.CreateXor(A, B),
                                               Builder.CreateMul(C(2), Builder.CreateAnd(A, B)))
                           : Builder.CreateAdd(Builder.CreateOr(A, B), Builder.CreateAnd(A, B));
          break;
        case Instruction::Sub:
          Result = variant
                       ? Builder.CreateSub(Builder.CreateXor(A, B),
                                           Builder.CreateMul(C(2), Builder.CreateAnd(Builder.CreateNot(A), B)))
                       : Builder.CreateAdd(A, Builder.CreateAdd(Builder.CreateNot(B), C(1)));
          break;
        case Instruction::Xor:
          Result = variant ? Builder.CreateSub(Builder.CreateOr(A, B), Builder.CreateAnd(A, B))
                           : Builder.CreateAnd(Builder.CreateOr(A, B),
                                               Builder.CreateNot(Builder.CreateAnd(A, B)));
          break;
        case Instruction::And:
          Result = variant ? Builder.CreateSub(Builder.CreateOr(A, B), Builder.CreateXor(A, B))
                           : Builder.CreateNot(Builder.CreateOr(Builder.CreateNot(A), Builder.CreateNot(B)));
          break;
        case Instruction::Or:
          Result = variant ? Builder.CreateAdd(Builder.CreateXor(A, B), Builder.CreateAnd(A, B))
                           : Builder.CreateNot(Builder.CreateAnd(Builder.CreateNot(A), Builder.CreateNot(B)));
          break;
        default:
          continue;
        }
        if (Result != nullptr) {
          BO->replaceAllUsesWith(Result);
          toErase.push_back(BO);
          changed = true;
        }
      }
    }
    for (Instruction *I : toErase) {
      I->eraseFromParent();
    }
    return changed ? PreservedAnalyses::none() : PreservedAnalyses::all();
  }
};

// --- BCF-lite: entry bogus diamond ------------------------------------------

GlobalVariable *opaqueAnchor(Module &M) {
  if (GlobalVariable *Existing = M.getGlobalVariable("__whale_opaque_anchor")) {
    return Existing;
  }
  auto *Ty = Type::getInt32Ty(M.getContext());
  auto *Init = ConstantInt::get(Ty, 0x9E3779B9u);
  return new GlobalVariable(M, Ty, false, GlobalValue::InternalLinkage, Init,
                            "__whale_opaque_anchor");
}

struct WhaleBCFPass : PassInfoMixin<WhaleBCFPass> {
  PreservedAnalyses run(Function &F, FunctionAnalysisManager &) {
    if (F.hasFnAttribute(Attribute::OptimizeNone) || F.isDeclaration() ||
        F.empty() || hasEHConstructs(F)) {
      return PreservedAnalyses::all();
    }
    BasicBlock &Entry = F.getEntryBlock();
    if (!Entry.empty() && isa<PHINode>(Entry.front())) {
      return PreservedAnalyses::all(); // entry PHIs: leave alone
    }
    Instruction *Term = Entry.getTerminator();
    if (Term == nullptr || isa<InvokeInst>(Term)) {
      return PreservedAnalyses::all();
    }

    Module &M = *F.getParent();
    LLVMContext &Ctx = M.getContext();
    GlobalVariable *Anchor = opaqueAnchor(M);
    auto *I32 = Type::getInt32Ty(Ctx);

    // Opaque predicate from a volatile load: ((v * (v + 1)) & 1) == 0 is
    // always true (product of consecutive integers is even) but the
    // volatile load of an opaque anchor cannot be folded away.
    IRBuilder<> Builder(&Entry);
    Builder.SetInsertPoint(Term);
    Value *V = Builder.CreateLoad(I32, Anchor);
    cast<LoadInst>(V)->setVolatile(true);
    Value *Prod = Builder.CreateMul(V, Builder.CreateAdd(V, ConstantInt::get(I32, 1)));
    Value *Cond = Builder.CreateICmpEQ(Builder.CreateAnd(Prod, ConstantInt::get(I32, 1)),
                                       ConstantInt::get(I32, 0));

    BasicBlock *MergeBB = BasicBlock::Create(Ctx, "whale.merge", &F);
    BasicBlock *BogusBB = BasicBlock::Create(Ctx, "whale.bogus", &F);

    // Move the original terminator into MergeBB.
    MergeBB->splice(MergeBB->begin(), &Entry, Term->getIterator());

    // Successors' PHIs referenced Entry as predecessor; they now come
    // from MergeBB.
    for (BasicBlock *Succ : Term->successors()) {
      for (PHINode &Phi : Succ->phis()) {
        for (unsigned i = 0, e = Phi.getNumIncomingValues(); i < e; ++i) {
          if (Phi.getIncomingBlock(i) == &Entry) {
            Phi.setIncomingBlock(i, MergeBB);
          }
        }
      }
    }

    Builder.SetInsertPoint(&Entry);
    Builder.CreateCondBr(Cond, MergeBB, BogusBB);

    // Bogus block: junk arithmetic around the anchor, restored and
    // stored back through a volatile store so it cannot be deleted.
    IRBuilder<> Bogus(BogusBB);
    Value *BV = Bogus.CreateLoad(I32, Anchor);
    cast<LoadInst>(BV)->setVolatile(true);
    Value *Junk = Bogus.CreateXor(BV, ConstantInt::get(I32, 0xA5A5A5A5u));
    Junk = Bogus.CreateAdd(Junk, ConstantInt::get(I32, 0x1234567u));
    Junk = Bogus.CreateXor(Junk, ConstantInt::get(I32, 0xA5A5A5A5u));
    Junk = Bogus.CreateSub(Junk, ConstantInt::get(I32, 0x1234567u));
    Bogus.CreateStore(Junk, Anchor)->setVolatile(true);
    Bogus.CreateBr(MergeBB);

    return PreservedAnalyses::none();
  }
};

struct WhaleObfuscatePass : PassInfoMixin<WhaleObfuscatePass> {
  PreservedAnalyses run(Function &F, FunctionAnalysisManager &FAM) {
    // Environment switches for bisecting miscompiles in the field:
    // WHALE_OBF_DISABLE_BCF=1 / WHALE_OBF_DISABLE_SUB=1.
    static const bool DisableBCF = std::getenv("WHALE_OBF_DISABLE_BCF") != nullptr;
    static const bool DisableSUB = std::getenv("WHALE_OBF_DISABLE_SUB") != nullptr;
    PreservedAnalyses PA = PreservedAnalyses::all();
    if (WhaleBCFEnable && !DisableBCF) {
      PA.intersect(WhaleBCFPass().run(F, FAM));
    }
    if (WhaleSubEnable && !DisableSUB) {
      PA.intersect(WhaleSubPass().run(F, FAM));
    }
    return PA;
  }
};

void registerPasses(PassBuilder &PB) {
  PB.registerOptimizerLastEPCallback(
      [](ModulePassManager &MPM, OptimizationLevel, ThinOrFullLTOPhase) {
        if (!WhaleSubEnable && !WhaleBCFEnable) {
          return;
        }
        MPM.addPass(createModuleToFunctionPassAdaptor(WhaleObfuscatePass()));
      });
}

} // namespace

#if defined(_WIN32)
#define WHALE_OBF_EXPORT __declspec(dllexport)
#else
#define WHALE_OBF_EXPORT __attribute__((visibility("default")))
#endif

extern "C" LLVM_ATTRIBUTE_WEAK WHALE_OBF_EXPORT PassPluginLibraryInfo
llvmGetPassPluginInfo() {
  return {LLVM_PLUGIN_API_VERSION, "WhaleObfuscator", "0.1", registerPasses};
}
