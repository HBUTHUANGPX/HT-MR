; ModuleID = '__compute_module_multiply_reduce_fusion.3_kernel_module'
source_filename = "__compute_module_multiply_reduce_fusion.3_kernel_module"
target datalayout = "e-m:e-p270:32:32-p271:32:32-p272:64:64-i64:64-i128:128-f80:128-n8:16:32:64-S128"
target triple = "x86_64-unknown-linux-gnu"

; Function Attrs: nofree norecurse nosync nounwind memory(readwrite, target_mem0: none, target_mem1: none) uwtable
define noalias noundef ptr @multiply_reduce_fusion.3(ptr readonly captures(none) %0) local_unnamed_addr #0 {
vector.ph:
  %1 = getelementptr inbounds nuw i8, ptr %0, i64 24
  %2 = load ptr, ptr %1, align 8, !invariant.load !3
  %3 = load ptr, ptr %2, align 8, !invariant.load !3, !dereferenceable !4
  %4 = getelementptr inbounds nuw i8, ptr %2, i64 16
  %5 = load ptr, ptr %4, align 8, !invariant.load !3, !dereferenceable !4
  %6 = getelementptr inbounds nuw i8, ptr %2, i64 32
  %7 = load ptr, ptr %6, align 8, !invariant.load !3, !dereferenceable !5
  tail call void @llvm.experimental.noalias.scope.decl(metadata !6)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !9)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !11)
  br label %vector.body

vector.body:                                      ; preds = %vector.body, %vector.ph
  %index = phi i64 [ 0, %vector.ph ], [ %index.next, %vector.body ]
  %8 = mul nuw nsw i64 %index, 3
  %9 = getelementptr inbounds nuw double, ptr %3, i64 %8
  %wide.vec = load <12 x double>, ptr %9, align 8, !invariant.load !3, !alias.scope !6, !noalias !13
  %10 = getelementptr inbounds nuw double, ptr %5, i64 %8
  %wide.vec4 = load <12 x double>, ptr %10, align 8, !invariant.load !3, !alias.scope !9, !noalias !14
  %11 = fmul <12 x double> %wide.vec, %wide.vec4
  %12 = shufflevector <12 x double> %11, <12 x double> poison, <4 x i32> <i32 0, i32 3, i32 6, i32 9>
  %13 = fadd reassoc <4 x double> %12, zeroinitializer
  %14 = fmul <12 x double> %wide.vec, %wide.vec4
  %15 = shufflevector <12 x double> %14, <12 x double> poison, <4 x i32> <i32 1, i32 4, i32 7, i32 10>
  %16 = fadd reassoc <4 x double> %13, %15
  %17 = fmul <12 x double> %wide.vec, %wide.vec4
  %18 = shufflevector <12 x double> %17, <12 x double> poison, <4 x i32> <i32 2, i32 5, i32 8, i32 11>
  %19 = fadd reassoc <4 x double> %16, %18
  %20 = getelementptr inbounds nuw double, ptr %7, i64 %index
  store <4 x double> %19, ptr %20, align 8, !alias.scope !11, !noalias !15
  %index.next = add nuw i64 %index, 4
  %21 = icmp eq i64 %index.next, 544
  br i1 %21, label %scalar.ph, label %vector.body, !llvm.loop !16

scalar.ph:                                        ; preds = %vector.body, %scalar.ph
  %22 = phi i64 [ %45, %scalar.ph ], [ 544, %vector.body ]
  %23 = mul nuw nsw i64 %22, 3
  %24 = getelementptr inbounds nuw double, ptr %3, i64 %23
  %25 = load double, ptr %24, align 8, !invariant.load !3, !alias.scope !6, !noalias !13
  %26 = getelementptr inbounds nuw double, ptr %5, i64 %23
  %27 = load double, ptr %26, align 8, !invariant.load !3, !alias.scope !9, !noalias !14
  %28 = fmul double %25, %27
  %29 = fadd reassoc double %28, 0.000000e+00
  %30 = add nuw nsw i64 %23, 1
  %31 = getelementptr inbounds nuw double, ptr %3, i64 %30
  %32 = load double, ptr %31, align 8, !invariant.load !3, !alias.scope !6, !noalias !13
  %33 = getelementptr inbounds nuw double, ptr %5, i64 %30
  %34 = load double, ptr %33, align 8, !invariant.load !3, !alias.scope !9, !noalias !14
  %35 = fmul double %32, %34
  %36 = fadd reassoc double %29, %35
  %37 = add nuw nsw i64 %23, 2
  %38 = getelementptr inbounds nuw double, ptr %3, i64 %37
  %39 = load double, ptr %38, align 8, !invariant.load !3, !alias.scope !6, !noalias !13
  %40 = getelementptr inbounds nuw double, ptr %5, i64 %37
  %41 = load double, ptr %40, align 8, !invariant.load !3, !alias.scope !9, !noalias !14
  %42 = fmul double %39, %41
  %43 = fadd reassoc double %36, %42
  %44 = getelementptr inbounds nuw double, ptr %7, i64 %22
  store double %43, ptr %44, align 8, !alias.scope !11, !noalias !15
  %45 = add nuw nsw i64 %22, 1
  %exitcond.not = icmp eq i64 %45, 545
  br i1 %exitcond.not, label %multiply_reduce_fusion.3_wrapped.exit, label %scalar.ph, !llvm.loop !20

multiply_reduce_fusion.3_wrapped.exit:            ; preds = %scalar.ph
  ret ptr null
}

; Function Attrs: mustprogress nocallback nofree nosync nounwind willreturn memory(inaccessiblemem: readwrite)
declare void @llvm.experimental.noalias.scope.decl(metadata) #1

attributes #0 = { nofree norecurse nosync nounwind memory(readwrite, target_mem0: none, target_mem1: none) uwtable "frame-pointer"="all" "prefer-vector-width"="256" }
attributes #1 = { mustprogress nocallback nofree nosync nounwind willreturn memory(inaccessiblemem: readwrite) }

!llvm.module.flags = !{!0, !1}
!xla_cpu_memory_region_name = !{!2}

!0 = !{i32 2, !"Debug Info Version", i32 3}
!1 = !{i32 1, !"xla_dylib_index", i64 10}
!2 = !{!"xla_cpu_emitter__loop_fusion_kernel_emitter__hlo_opcode__fusion"}
!3 = !{}
!4 = !{i64 13080}
!5 = !{i64 4360}
!6 = !{!7}
!7 = distinct !{!7, !8, !"multiply_reduce_fusion.3_wrapped: argument 0"}
!8 = distinct !{!8, !"multiply_reduce_fusion.3_wrapped"}
!9 = !{!10}
!10 = distinct !{!10, !8, !"multiply_reduce_fusion.3_wrapped: argument 1"}
!11 = !{!12}
!12 = distinct !{!12, !8, !"multiply_reduce_fusion.3_wrapped: argument 2"}
!13 = !{!10, !12}
!14 = !{!7, !12}
!15 = !{!7, !10}
!16 = distinct !{!16, !17, !18, !19}
!17 = !{!"llvm.loop.unroll.disable"}
!18 = !{!"llvm.loop.isvectorized", i32 1}
!19 = !{!"llvm.loop.unroll.runtime.disable"}
!20 = distinct !{!20, !17, !18}
