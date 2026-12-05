; ModuleID = '__compute_module_reduce_sqrt_fusion.2_kernel_module'
source_filename = "__compute_module_reduce_sqrt_fusion.2_kernel_module"
target datalayout = "e-m:e-p270:32:32-p271:32:32-p272:64:64-i64:64-i128:128-f80:128-n8:16:32:64-S128"
target triple = "x86_64-unknown-linux-gnu"

; Function Attrs: mustprogress nofree norecurse nosync nounwind willreturn memory(readwrite, target_mem0: none, target_mem1: none) uwtable
define noalias noundef ptr @reduce_sqrt_fusion.2(ptr readonly captures(none) %0) local_unnamed_addr #0 {
reduce_sqrt_fusion.2_wrapped.exit:
  %1 = getelementptr inbounds nuw i8, ptr %0, i64 24
  %2 = load ptr, ptr %1, align 8, !invariant.load !3
  %3 = load ptr, ptr %2, align 8, !invariant.load !3, !dereferenceable !4
  tail call void @llvm.experimental.noalias.scope.decl(metadata !5)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !8)
  %4 = load double, ptr %3, align 8, !invariant.load !3, !alias.scope !5, !noalias !8
  %5 = fmul double %4, %4
  %6 = getelementptr inbounds nuw i8, ptr %3, i64 8
  %7 = load double, ptr %6, align 8, !invariant.load !3, !alias.scope !5, !noalias !8
  %8 = fmul double %7, %7
  %9 = fadd reassoc double %5, %8
  %10 = getelementptr inbounds nuw i8, ptr %3, i64 16
  %11 = load double, ptr %10, align 8, !invariant.load !3, !alias.scope !5, !noalias !8
  %12 = fmul double %11, %11
  %13 = fadd reassoc double %9, %12
  %14 = getelementptr inbounds nuw i8, ptr %3, i64 24
  %15 = load double, ptr %14, align 8, !invariant.load !3, !alias.scope !5, !noalias !8
  %16 = fmul double %15, %15
  %17 = fadd reassoc double %13, %16
  %18 = getelementptr inbounds nuw i8, ptr %2, i64 16
  %19 = load ptr, ptr %18, align 8, !invariant.load !3, !dereferenceable !10
  %20 = tail call double @llvm.sqrt.f64(double %17)
  store double %20, ptr %19, align 8, !alias.scope !8, !noalias !5
  ret ptr null
}

; Function Attrs: mustprogress nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none)
declare double @llvm.sqrt.f64(double) #1

; Function Attrs: mustprogress nocallback nofree nosync nounwind willreturn memory(inaccessiblemem: readwrite)
declare void @llvm.experimental.noalias.scope.decl(metadata) #2

attributes #0 = { mustprogress nofree norecurse nosync nounwind willreturn memory(readwrite, target_mem0: none, target_mem1: none) uwtable "frame-pointer"="all" "prefer-vector-width"="256" }
attributes #1 = { mustprogress nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none) }
attributes #2 = { mustprogress nocallback nofree nosync nounwind willreturn memory(inaccessiblemem: readwrite) }

!llvm.module.flags = !{!0, !1}
!xla_cpu_memory_region_name = !{!2}

!0 = !{i32 2, !"Debug Info Version", i32 3}
!1 = !{i32 1, !"xla_dylib_index", i64 19}
!2 = !{!"xla_cpu_emitter__loop_fusion_kernel_emitter__hlo_opcode__fusion"}
!3 = !{}
!4 = !{i64 32}
!5 = !{!6}
!6 = distinct !{!6, !7, !"reduce_sqrt_fusion.2_wrapped: argument 0"}
!7 = distinct !{!7, !"reduce_sqrt_fusion.2_wrapped"}
!8 = !{!9}
!9 = distinct !{!9, !7, !"reduce_sqrt_fusion.2_wrapped: argument 1"}
!10 = !{i64 8}
