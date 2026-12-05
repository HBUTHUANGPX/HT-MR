; ModuleID = '__compute_module_bitcast_dynamic-update-slice_fusion.495_kernel_module'
source_filename = "__compute_module_bitcast_dynamic-update-slice_fusion.495_kernel_module"
target datalayout = "e-m:e-p270:32:32-p271:32:32-p272:64:64-i64:64-i128:128-f80:128-n8:16:32:64-S128"
target triple = "x86_64-unknown-linux-gnu"

; Function Attrs: nofree norecurse nosync nounwind memory(readwrite, target_mem0: none, target_mem1: none) uwtable
define noalias noundef ptr @bitcast_dynamic-update-slice_fusion.495(ptr readonly captures(none) %0) local_unnamed_addr #0 {
  %2 = getelementptr inbounds nuw i8, ptr %0, i64 24
  %3 = load ptr, ptr %2, align 8, !invariant.load !3
  %4 = load ptr, ptr %3, align 8, !invariant.load !3, !dereferenceable !4
  %5 = getelementptr inbounds nuw i8, ptr %3, i64 16
  %6 = load ptr, ptr %5, align 8, !invariant.load !3, !dereferenceable !4
  %7 = getelementptr inbounds nuw i8, ptr %3, i64 32
  %8 = load ptr, ptr %7, align 8, !invariant.load !3, !dereferenceable !5
  %9 = getelementptr inbounds nuw i8, ptr %3, i64 48
  %10 = load ptr, ptr %9, align 8, !invariant.load !3, !dereferenceable !6
  %11 = getelementptr inbounds nuw i8, ptr %3, i64 64
  %12 = load ptr, ptr %11, align 8, !invariant.load !3, !dereferenceable !7
  tail call void @llvm.experimental.noalias.scope.decl(metadata !8)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !11)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !13)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !15)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !17)
  %13 = getelementptr inbounds nuw i8, ptr %8, i64 8
  %14 = getelementptr inbounds nuw i8, ptr %6, i64 8
  %15 = getelementptr inbounds nuw i8, ptr %6, i64 16
  %16 = getelementptr inbounds nuw i8, ptr %4, i64 8
  %17 = getelementptr inbounds nuw i8, ptr %6, i64 8
  %18 = getelementptr inbounds nuw i8, ptr %4, i64 16
  %19 = getelementptr inbounds nuw i8, ptr %6, i64 16
  br label %20

20:                                               ; preds = %1, %.split5.us
  %21 = phi i64 [ 0, %1 ], [ %70, %.split5.us ]
  %22 = icmp eq i64 %21, 0
  %.idx1 = mul nuw nsw i64 %21, 24
  %23 = getelementptr i8, ptr %12, i64 %.idx1
  br i1 %22, label %.split.us.preheader, label %.split

.split.us.preheader:                              ; preds = %20
  %24 = load double, ptr %4, align 8, !invariant.load !3, !alias.scope !8, !noalias !19
  %.val.us = load double, ptr %8, align 8
  %25 = fmul double %.val.us, 5.000000e-01
  %26 = load double, ptr %6, align 8, !invariant.load !3, !alias.scope !20
  %27 = fmul double %25, %26
  %28 = fadd double %24, %27
  store double %28, ptr %23, align 8, !alias.scope !17, !noalias !23
  %29 = load double, ptr %16, align 8, !invariant.load !3, !alias.scope !8, !noalias !19
  %.val.us.1 = load double, ptr %8, align 8
  %30 = fmul double %.val.us.1, 5.000000e-01
  %31 = load double, ptr %17, align 8, !invariant.load !3, !alias.scope !20
  %32 = fmul double %30, %31
  %33 = fadd double %29, %32
  %34 = getelementptr i8, ptr %23, i64 8
  store double %33, ptr %34, align 8, !alias.scope !17, !noalias !23
  %35 = load double, ptr %18, align 8, !invariant.load !3, !alias.scope !8, !noalias !19
  %.val.us.2 = load double, ptr %8, align 8
  %36 = fmul double %.val.us.2, 5.000000e-01
  %37 = load double, ptr %19, align 8, !invariant.load !3, !alias.scope !20
  %38 = fmul double %36, %37
  %39 = fadd double %35, %38
  br label %.split5.us

.split:                                           ; preds = %20
  %.idx = mul nuw nsw i64 %21, 56
  %40 = getelementptr i8, ptr %10, i64 %.idx
  %41 = load double, ptr %13, align 8, !invariant.load !3, !alias.scope !13, !noalias !24
  %42 = load double, ptr %40, align 8, !invariant.load !3, !alias.scope !15, !noalias !25
  %43 = load double, ptr %6, align 8, !invariant.load !3, !alias.scope !11, !noalias !26
  %44 = fmul double %43, 5.000000e-01
  %45 = fsub double %42, %44
  %.val3 = load double, ptr %8, align 8
  %46 = fmul double %.val3, 5.000000e-01
  %47 = fmul double %43, %46
  %48 = fmul double %41, %45
  %49 = fadd double %48, %47
  store double %49, ptr %23, align 8, !alias.scope !17, !noalias !23
  %50 = getelementptr i8, ptr %40, i64 8
  %51 = load double, ptr %50, align 8, !invariant.load !3, !alias.scope !15, !noalias !25
  %52 = load double, ptr %14, align 8, !invariant.load !3, !alias.scope !11, !noalias !26
  %53 = fmul double %52, 5.000000e-01
  %54 = fsub double %51, %53
  %.val3.1 = load double, ptr %8, align 8
  %55 = fmul double %.val3.1, 5.000000e-01
  %56 = fmul double %52, %55
  %57 = fmul double %41, %54
  %58 = fadd double %57, %56
  %59 = getelementptr i8, ptr %23, i64 8
  store double %58, ptr %59, align 8, !alias.scope !17, !noalias !23
  %60 = getelementptr i8, ptr %40, i64 16
  %61 = load double, ptr %60, align 8, !invariant.load !3, !alias.scope !15, !noalias !25
  %62 = load double, ptr %15, align 8, !invariant.load !3, !alias.scope !11, !noalias !26
  %63 = fmul double %62, 5.000000e-01
  %64 = fsub double %61, %63
  %.val3.2 = load double, ptr %8, align 8
  %65 = fmul double %.val3.2, 5.000000e-01
  %66 = fmul double %62, %65
  %67 = fmul double %41, %64
  %68 = fadd double %67, %66
  br label %.split5.us

.split5.us:                                       ; preds = %.split, %.split.us.preheader
  %.sink = phi double [ %68, %.split ], [ %39, %.split.us.preheader ]
  %69 = getelementptr i8, ptr %23, i64 16
  store double %.sink, ptr %69, align 8, !alias.scope !17, !noalias !23
  %70 = add nuw nsw i64 %21, 1
  %exitcond.not = icmp eq i64 %70, 14
  br i1 %exitcond.not, label %bitcast_dynamic-update-slice_fusion.495_wrapped.exit, label %20, !llvm.loop !27

bitcast_dynamic-update-slice_fusion.495_wrapped.exit: ; preds = %.split5.us
  ret ptr null
}

; Function Attrs: mustprogress nocallback nofree nosync nounwind willreturn memory(inaccessiblemem: readwrite)
declare void @llvm.experimental.noalias.scope.decl(metadata) #1

attributes #0 = { nofree norecurse nosync nounwind memory(readwrite, target_mem0: none, target_mem1: none) uwtable "frame-pointer"="all" "prefer-vector-width"="256" }
attributes #1 = { mustprogress nocallback nofree nosync nounwind willreturn memory(inaccessiblemem: readwrite) }

!llvm.module.flags = !{!0, !1}
!xla_cpu_memory_region_name = !{!2}

!0 = !{i32 2, !"Debug Info Version", i32 3}
!1 = !{i32 1, !"xla_dylib_index", i64 0}
!2 = !{!"xla_cpu_emitter__loop_fusion_kernel_emitter__hlo_opcode__fusion"}
!3 = !{}
!4 = !{i64 24}
!5 = !{i64 95232}
!6 = !{i64 3110912}
!7 = !{i64 336}
!8 = !{!9}
!9 = distinct !{!9, !10, !"bitcast_dynamic-update-slice_fusion.495_wrapped: argument 0"}
!10 = distinct !{!10, !"bitcast_dynamic-update-slice_fusion.495_wrapped"}
!11 = !{!12}
!12 = distinct !{!12, !10, !"bitcast_dynamic-update-slice_fusion.495_wrapped: argument 1"}
!13 = !{!14}
!14 = distinct !{!14, !10, !"bitcast_dynamic-update-slice_fusion.495_wrapped: argument 2"}
!15 = !{!16}
!16 = distinct !{!16, !10, !"bitcast_dynamic-update-slice_fusion.495_wrapped: argument 3"}
!17 = !{!18}
!18 = distinct !{!18, !10, !"bitcast_dynamic-update-slice_fusion.495_wrapped: argument 4"}
!19 = !{!12, !14, !16, !18}
!20 = !{!21}
!21 = distinct !{!21, !22, !"fused_computation_1967_mul_23441: argument 0"}
!22 = distinct !{!22, !"fused_computation_1967_mul_23441"}
!23 = !{!9, !12, !14, !16}
!24 = !{!9, !12, !16, !18}
!25 = !{!9, !12, !14, !18}
!26 = !{!9, !14, !16, !18}
!27 = distinct !{!27, !28}
!28 = !{!"llvm.loop.unroll.disable"}
