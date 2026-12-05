; ModuleID = '__compute_module_sqrt_add_fusion_kernel_module'
source_filename = "__compute_module_sqrt_add_fusion_kernel_module"
target datalayout = "e-m:e-p270:32:32-p271:32:32-p272:64:64-i64:64-i128:128-f80:128-n8:16:32:64-S128"
target triple = "x86_64-unknown-linux-gnu"

; Function Attrs: nofree norecurse nosync nounwind memory(readwrite, target_mem0: none, target_mem1: none) uwtable
define noalias noundef ptr @sqrt_add_fusion(ptr readonly captures(none) %0) local_unnamed_addr #0 {
  %2 = getelementptr inbounds nuw i8, ptr %0, i64 24
  %3 = load ptr, ptr %2, align 8, !invariant.load !3
  %4 = load ptr, ptr %3, align 8, !invariant.load !3, !dereferenceable !4
  %5 = getelementptr inbounds nuw i8, ptr %3, i64 16
  %6 = load ptr, ptr %5, align 8, !invariant.load !3, !dereferenceable !5
  %7 = getelementptr inbounds nuw i8, ptr %3, i64 32
  %8 = load ptr, ptr %7, align 8, !invariant.load !3, !dereferenceable !5
  %9 = getelementptr inbounds nuw i8, ptr %3, i64 48
  %10 = load ptr, ptr %9, align 8, !invariant.load !3, !dereferenceable !4
  tail call void @llvm.experimental.noalias.scope.decl(metadata !6)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !9)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !11)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !13)
  br label %11

11:                                               ; preds = %1, %11
  %12 = phi i64 [ 0, %1 ], [ %42, %11 ]
  %13 = mul nuw nsw i64 %12, 3
  %14 = getelementptr inbounds nuw double, ptr %6, i64 %13
  %15 = load double, ptr %14, align 8, !invariant.load !3, !alias.scope !9, !noalias !15
  %16 = getelementptr inbounds nuw double, ptr %8, i64 %13
  %17 = load double, ptr %16, align 8, !invariant.load !3, !alias.scope !11, !noalias !16
  %18 = fsub double %15, %17
  %19 = fmul double %18, %18
  %20 = add nuw nsw i64 %13, 1
  %21 = getelementptr inbounds nuw double, ptr %6, i64 %20
  %22 = load double, ptr %21, align 8, !invariant.load !3, !alias.scope !9, !noalias !15
  %23 = getelementptr inbounds nuw double, ptr %8, i64 %20
  %24 = load double, ptr %23, align 8, !invariant.load !3, !alias.scope !11, !noalias !16
  %25 = fsub double %22, %24
  %26 = fmul double %25, %25
  %27 = fadd reassoc double %19, %26
  %28 = add nuw nsw i64 %13, 2
  %29 = getelementptr inbounds nuw double, ptr %6, i64 %28
  %30 = load double, ptr %29, align 8, !invariant.load !3, !alias.scope !9, !noalias !15
  %31 = getelementptr inbounds nuw double, ptr %8, i64 %28
  %32 = load double, ptr %31, align 8, !invariant.load !3, !alias.scope !11, !noalias !16
  %33 = fsub double %30, %32
  %34 = fmul double %33, %33
  %35 = fadd reassoc double %27, %34
  %36 = tail call double @llvm.maximum.f64(double %35, double 1.000000e-18)
  %37 = tail call double @llvm.sqrt.f64(double %36)
  %38 = getelementptr inbounds nuw double, ptr %4, i64 %12
  %39 = load double, ptr %38, align 8, !invariant.load !3, !alias.scope !6, !noalias !17
  %40 = fadd double %37, %39
  %41 = getelementptr inbounds nuw double, ptr %10, i64 %12
  store double %40, ptr %41, align 8, !alias.scope !13, !noalias !18
  %42 = add nuw nsw i64 %12, 1
  %exitcond.not = icmp eq i64 %42, 5
  br i1 %exitcond.not, label %sqrt_add_fusion_wrapped.exit, label %11, !llvm.loop !19

sqrt_add_fusion_wrapped.exit:                     ; preds = %11
  ret ptr null
}

; Function Attrs: mustprogress nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none)
declare double @llvm.maximum.f64(double, double) #1

; Function Attrs: mustprogress nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none)
declare double @llvm.sqrt.f64(double) #1

; Function Attrs: mustprogress nocallback nofree nosync nounwind willreturn memory(inaccessiblemem: readwrite)
declare void @llvm.experimental.noalias.scope.decl(metadata) #2

attributes #0 = { nofree norecurse nosync nounwind memory(readwrite, target_mem0: none, target_mem1: none) uwtable "frame-pointer"="all" "prefer-vector-width"="256" }
attributes #1 = { mustprogress nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none) }
attributes #2 = { mustprogress nocallback nofree nosync nounwind willreturn memory(inaccessiblemem: readwrite) }

!llvm.module.flags = !{!0, !1}
!xla_cpu_memory_region_name = !{!2}

!0 = !{i32 2, !"Debug Info Version", i32 3}
!1 = !{i32 1, !"xla_dylib_index", i64 14}
!2 = !{!"xla_cpu_emitter__loop_fusion_kernel_emitter__hlo_opcode__fusion"}
!3 = !{}
!4 = !{i64 40}
!5 = !{i64 120}
!6 = !{!7}
!7 = distinct !{!7, !8, !"sqrt_add_fusion_wrapped: argument 0"}
!8 = distinct !{!8, !"sqrt_add_fusion_wrapped"}
!9 = !{!10}
!10 = distinct !{!10, !8, !"sqrt_add_fusion_wrapped: argument 1"}
!11 = !{!12}
!12 = distinct !{!12, !8, !"sqrt_add_fusion_wrapped: argument 2"}
!13 = !{!14}
!14 = distinct !{!14, !8, !"sqrt_add_fusion_wrapped: argument 3"}
!15 = !{!7, !12, !14}
!16 = !{!7, !10, !14}
!17 = !{!10, !12, !14}
!18 = !{!7, !10, !12}
!19 = distinct !{!19, !20}
!20 = !{!"llvm.loop.unroll.disable"}
