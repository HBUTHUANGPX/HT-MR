; ModuleID = '__compute_module_broadcast_divide_fusion.2_kernel_module'
source_filename = "__compute_module_broadcast_divide_fusion.2_kernel_module"
target datalayout = "e-m:e-p270:32:32-p271:32:32-p272:64:64-i64:64-i128:128-f80:128-n8:16:32:64-S128"
target triple = "x86_64-unknown-linux-gnu"

; Function Attrs: mustprogress nofree norecurse nosync nounwind willreturn memory(readwrite, target_mem0: none, target_mem1: none) uwtable
define noalias noundef ptr @broadcast_divide_fusion.2(ptr readonly captures(none) %0) local_unnamed_addr #0 {
broadcast_divide_fusion.2_wrapped.exit:
  %1 = getelementptr inbounds nuw i8, ptr %0, i64 24
  %2 = load ptr, ptr %1, align 8, !invariant.load !3
  %3 = load ptr, ptr %2, align 8, !invariant.load !3, !dereferenceable !4
  %4 = getelementptr inbounds nuw i8, ptr %2, i64 16
  %5 = load ptr, ptr %4, align 8, !invariant.load !3, !dereferenceable !5
  %6 = getelementptr inbounds nuw i8, ptr %2, i64 32
  %7 = load ptr, ptr %6, align 8, !invariant.load !3, !dereferenceable !4
  tail call void @llvm.experimental.noalias.scope.decl(metadata !6)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !9)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !11)
  %8 = load double, ptr %5, align 8, !invariant.load !3, !alias.scope !9, !noalias !13
  %9 = load double, ptr %3, align 8, !invariant.load !3, !alias.scope !6, !noalias !14
  %10 = fdiv double %9, %8
  store double %10, ptr %7, align 8, !alias.scope !11, !noalias !15
  %11 = getelementptr inbounds nuw i8, ptr %3, i64 8
  %12 = load double, ptr %11, align 8, !invariant.load !3, !alias.scope !6, !noalias !14
  %13 = fdiv double %12, %8
  %14 = getelementptr inbounds nuw i8, ptr %7, i64 8
  store double %13, ptr %14, align 8, !alias.scope !11, !noalias !15
  %15 = getelementptr inbounds nuw i8, ptr %3, i64 16
  %16 = load double, ptr %15, align 8, !invariant.load !3, !alias.scope !6, !noalias !14
  %17 = fdiv double %16, %8
  %18 = getelementptr inbounds nuw i8, ptr %7, i64 16
  store double %17, ptr %18, align 8, !alias.scope !11, !noalias !15
  %19 = getelementptr inbounds nuw i8, ptr %3, i64 24
  %20 = load double, ptr %19, align 8, !invariant.load !3, !alias.scope !6, !noalias !14
  %21 = fdiv double %20, %8
  %22 = getelementptr inbounds nuw i8, ptr %7, i64 24
  store double %21, ptr %22, align 8, !alias.scope !11, !noalias !15
  ret ptr null
}

; Function Attrs: mustprogress nocallback nofree nosync nounwind willreturn memory(inaccessiblemem: readwrite)
declare void @llvm.experimental.noalias.scope.decl(metadata) #1

attributes #0 = { mustprogress nofree norecurse nosync nounwind willreturn memory(readwrite, target_mem0: none, target_mem1: none) uwtable "frame-pointer"="all" "prefer-vector-width"="256" }
attributes #1 = { mustprogress nocallback nofree nosync nounwind willreturn memory(inaccessiblemem: readwrite) }

!llvm.module.flags = !{!0, !1}
!xla_cpu_memory_region_name = !{!2}

!0 = !{i32 2, !"Debug Info Version", i32 3}
!1 = !{i32 1, !"xla_dylib_index", i64 18}
!2 = !{!"xla_cpu_emitter__loop_fusion_kernel_emitter__hlo_opcode__fusion"}
!3 = !{}
!4 = !{i64 32}
!5 = !{i64 8}
!6 = !{!7}
!7 = distinct !{!7, !8, !"broadcast_divide_fusion.2_wrapped: argument 0"}
!8 = distinct !{!8, !"broadcast_divide_fusion.2_wrapped"}
!9 = !{!10}
!10 = distinct !{!10, !8, !"broadcast_divide_fusion.2_wrapped: argument 1"}
!11 = !{!12}
!12 = distinct !{!12, !8, !"broadcast_divide_fusion.2_wrapped: argument 2"}
!13 = !{!7, !12}
!14 = !{!10, !12}
!15 = !{!7, !10}
