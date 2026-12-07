; ModuleID = '__compute_module_multiply_reduce_fusion.2_kernel_module'
source_filename = "__compute_module_multiply_reduce_fusion.2_kernel_module"
target datalayout = "e-m:e-p270:32:32-p271:32:32-p272:64:64-i64:64-i128:128-f80:128-n8:16:32:64-S128"
target triple = "x86_64-unknown-linux-gnu"

; Function Attrs: nofree norecurse nosync nounwind memory(readwrite, target_mem0: none, target_mem1: none) uwtable
define noalias noundef ptr @multiply_reduce_fusion.2(ptr readonly captures(none) %0) local_unnamed_addr #0 {
vector.ph:
  %1 = getelementptr inbounds nuw i8, ptr %0, i64 24
  %2 = load ptr, ptr %1, align 8, !invariant.load !3
  %3 = load ptr, ptr %2, align 8, !invariant.load !3, !dereferenceable !4
  %4 = getelementptr inbounds nuw i8, ptr %2, i64 16
  %5 = load ptr, ptr %4, align 8, !invariant.load !3, !dereferenceable !5
  tail call void @llvm.experimental.noalias.scope.decl(metadata !6)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !9)
  br label %vector.body

vector.body:                                      ; preds = %vector.body, %vector.ph
  %index = phi i64 [ 0, %vector.ph ], [ %index.next, %vector.body ]
  %6 = mul nuw nsw i64 %index, 24
  %7 = getelementptr i8, ptr %3, i64 %6
  %wide.vec = load <12 x double>, ptr %7, align 8, !invariant.load !3, !alias.scope !6, !noalias !9
  %8 = fmul <12 x double> %wide.vec, %wide.vec
  %9 = shufflevector <12 x double> %8, <12 x double> poison, <4 x i32> <i32 0, i32 3, i32 6, i32 9>
  %10 = fmul <12 x double> %wide.vec, %wide.vec
  %11 = shufflevector <12 x double> %10, <12 x double> poison, <4 x i32> <i32 1, i32 4, i32 7, i32 10>
  %12 = fadd reassoc <4 x double> %9, %11
  %13 = fmul <12 x double> %wide.vec, %wide.vec
  %14 = shufflevector <12 x double> %13, <12 x double> poison, <4 x i32> <i32 2, i32 5, i32 8, i32 11>
  %15 = fadd reassoc <4 x double> %12, %14
  %16 = getelementptr inbounds nuw double, ptr %5, i64 %index
  store <4 x double> %15, ptr %16, align 8, !alias.scope !9, !noalias !6
  %index.next = add nuw i64 %index, 4
  %17 = icmp eq i64 %index.next, 544
  br i1 %17, label %.preheader, label %vector.body, !llvm.loop !11

.preheader:                                       ; preds = %vector.body, %.preheader
  %18 = phi i64 [ %31, %.preheader ], [ 544, %vector.body ]
  %.idx = mul nuw nsw i64 %18, 24
  %19 = getelementptr i8, ptr %3, i64 %.idx
  %20 = load double, ptr %19, align 8, !invariant.load !3, !alias.scope !6, !noalias !9
  %21 = fmul double %20, %20
  %22 = getelementptr i8, ptr %19, i64 8
  %23 = load double, ptr %22, align 8, !invariant.load !3, !alias.scope !6, !noalias !9
  %24 = fmul double %23, %23
  %25 = fadd reassoc double %21, %24
  %26 = getelementptr i8, ptr %19, i64 16
  %27 = load double, ptr %26, align 8, !invariant.load !3, !alias.scope !6, !noalias !9
  %28 = fmul double %27, %27
  %29 = fadd reassoc double %25, %28
  %30 = getelementptr inbounds nuw double, ptr %5, i64 %18
  store double %29, ptr %30, align 8, !alias.scope !9, !noalias !6
  %31 = add nuw nsw i64 %18, 1
  %exitcond.not = icmp eq i64 %31, 545
  br i1 %exitcond.not, label %multiply_reduce_fusion.2_wrapped.exit, label %.preheader, !llvm.loop !15

multiply_reduce_fusion.2_wrapped.exit:            ; preds = %.preheader
  ret ptr null
}

; Function Attrs: mustprogress nocallback nofree nosync nounwind willreturn memory(inaccessiblemem: readwrite)
declare void @llvm.experimental.noalias.scope.decl(metadata) #1

attributes #0 = { nofree norecurse nosync nounwind memory(readwrite, target_mem0: none, target_mem1: none) uwtable "frame-pointer"="all" "prefer-vector-width"="256" }
attributes #1 = { mustprogress nocallback nofree nosync nounwind willreturn memory(inaccessiblemem: readwrite) }

!llvm.module.flags = !{!0, !1}
!xla_cpu_memory_region_name = !{!2}

!0 = !{i32 2, !"Debug Info Version", i32 3}
!1 = !{i32 1, !"xla_dylib_index", i64 9}
!2 = !{!"xla_cpu_emitter__loop_fusion_kernel_emitter__hlo_opcode__fusion"}
!3 = !{}
!4 = !{i64 13080}
!5 = !{i64 4360}
!6 = !{!7}
!7 = distinct !{!7, !8, !"multiply_reduce_fusion.2_wrapped: argument 0"}
!8 = distinct !{!8, !"multiply_reduce_fusion.2_wrapped"}
!9 = !{!10}
!10 = distinct !{!10, !8, !"multiply_reduce_fusion.2_wrapped: argument 1"}
!11 = distinct !{!11, !12, !13, !14}
!12 = !{!"llvm.loop.unroll.disable"}
!13 = !{!"llvm.loop.isvectorized", i32 1}
!14 = !{!"llvm.loop.unroll.runtime.disable"}
!15 = distinct !{!15, !12, !13}
