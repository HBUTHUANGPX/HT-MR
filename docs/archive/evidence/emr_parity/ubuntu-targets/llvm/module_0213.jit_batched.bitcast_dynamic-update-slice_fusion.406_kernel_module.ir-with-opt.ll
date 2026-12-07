; ModuleID = '__compute_module_bitcast_dynamic-update-slice_fusion.406_kernel_module'
source_filename = "__compute_module_bitcast_dynamic-update-slice_fusion.406_kernel_module"
target datalayout = "e-m:e-p270:32:32-p271:32:32-p272:64:64-i64:64-i128:128-f80:128-n8:16:32:64-S128"
target triple = "x86_64-unknown-linux-gnu"

; Function Attrs: nofree norecurse nosync nounwind memory(readwrite, target_mem0: none, target_mem1: none) uwtable
define noalias noundef ptr @bitcast_dynamic-update-slice_fusion.406(ptr readonly captures(none) %0) local_unnamed_addr #0 {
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
  %13 = getelementptr inbounds nuw i8, ptr %3, i64 80
  %14 = load ptr, ptr %13, align 8, !invariant.load !3, !dereferenceable !8
  tail call void @llvm.experimental.noalias.scope.decl(metadata !9)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !12)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !14)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !16)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !18)
  %15 = getelementptr inbounds nuw i8, ptr %6, i64 8
  %16 = getelementptr inbounds nuw i8, ptr %6, i64 16
  %17 = getelementptr inbounds nuw i8, ptr %4, i64 8
  %18 = getelementptr inbounds nuw i8, ptr %6, i64 8
  %19 = getelementptr inbounds nuw i8, ptr %4, i64 16
  %20 = getelementptr inbounds nuw i8, ptr %6, i64 16
  br label %21

21:                                               ; preds = %1, %.split9.us
  %22 = phi i64 [ 0, %1 ], [ %85, %.split9.us ]
  %23 = icmp eq i64 %22, 0
  %.idx2 = mul nuw nsw i64 %22, 24
  %24 = getelementptr i8, ptr %14, i64 %.idx2
  br i1 %23, label %.split.us.preheader, label %.split

.split.us.preheader:                              ; preds = %21
  %25 = load double, ptr %4, align 8, !invariant.load !3, !alias.scope !9, !noalias !20
  %.val.us = load i64, ptr %10, align 4
  %26 = tail call i64 @llvm.smax.i64(i64 %.val.us, i64 0)
  %27 = tail call i64 @llvm.umin.i64(i64 %26, i64 3966)
  %.idx.i.us = mul nuw nsw i64 %27, 24
  %28 = getelementptr i8, ptr %8, i64 %.idx.i.us
  %29 = load double, ptr %28, align 8, !invariant.load !3, !alias.scope !22
  %30 = fmul double %29, 5.000000e-01
  %31 = load double, ptr %6, align 8, !invariant.load !3, !alias.scope !12, !noalias !25
  %32 = fmul double %31, %30
  %33 = fadd double %25, %32
  store double %33, ptr %24, align 8, !alias.scope !18, !noalias !26
  %34 = load double, ptr %17, align 8, !invariant.load !3, !alias.scope !9, !noalias !20
  %.val.us.1 = load i64, ptr %10, align 4
  %35 = tail call i64 @llvm.smax.i64(i64 %.val.us.1, i64 0)
  %36 = tail call i64 @llvm.umin.i64(i64 %35, i64 3966)
  %.idx.i.us.1 = mul nuw nsw i64 %36, 24
  %37 = getelementptr i8, ptr %8, i64 %.idx.i.us.1
  %38 = load double, ptr %37, align 8, !invariant.load !3, !alias.scope !22
  %39 = fmul double %38, 5.000000e-01
  %40 = load double, ptr %18, align 8, !invariant.load !3, !alias.scope !12, !noalias !25
  %41 = fmul double %40, %39
  %42 = fadd double %34, %41
  %43 = getelementptr i8, ptr %24, i64 8
  store double %42, ptr %43, align 8, !alias.scope !18, !noalias !26
  %44 = load double, ptr %19, align 8, !invariant.load !3, !alias.scope !9, !noalias !20
  %.val.us.2 = load i64, ptr %10, align 4
  %45 = tail call i64 @llvm.smax.i64(i64 %.val.us.2, i64 0)
  %46 = tail call i64 @llvm.umin.i64(i64 %45, i64 3966)
  %.idx.i.us.2 = mul nuw nsw i64 %46, 24
  %47 = getelementptr i8, ptr %8, i64 %.idx.i.us.2
  %48 = load double, ptr %47, align 8, !invariant.load !3, !alias.scope !22
  %49 = fmul double %48, 5.000000e-01
  %50 = load double, ptr %20, align 8, !invariant.load !3, !alias.scope !12, !noalias !25
  %51 = fmul double %50, %49
  %52 = fadd double %44, %51
  br label %.split9.us

.split:                                           ; preds = %21
  %.idx = mul nuw nsw i64 %22, 56
  %53 = getelementptr i8, ptr %12, i64 %.idx
  %54 = load i64, ptr %10, align 4, !invariant.load !3, !alias.scope !14, !noalias !27
  %55 = tail call i64 @llvm.smax.i64(i64 %54, i64 0)
  %56 = tail call i64 @llvm.umin.i64(i64 %55, i64 3966)
  %.idx1 = mul nuw nsw i64 %56, 784
  %invariant.gep = getelementptr i8, ptr %53, i64 %.idx1
  %.idx.i6 = mul nuw nsw i64 %56, 24
  %57 = getelementptr i8, ptr %8, i64 %.idx.i6
  %58 = getelementptr i8, ptr %57, i64 8
  %59 = load double, ptr %58, align 8, !invariant.load !3, !alias.scope !28
  %60 = load double, ptr %57, align 8, !invariant.load !3, !alias.scope !31
  %61 = fmul double %60, 5.000000e-01
  %62 = load double, ptr %invariant.gep, align 8, !invariant.load !3, !alias.scope !16, !noalias !34
  %63 = load double, ptr %6, align 8, !invariant.load !3, !alias.scope !12, !noalias !25
  %64 = fmul double %63, 5.000000e-01
  %65 = fsub double %62, %64
  %66 = fmul double %63, %61
  %67 = fmul double %59, %65
  %68 = fadd double %67, %66
  store double %68, ptr %24, align 8, !alias.scope !18, !noalias !26
  %gep.1 = getelementptr i8, ptr %invariant.gep, i64 8
  %69 = load double, ptr %gep.1, align 8, !invariant.load !3, !alias.scope !16, !noalias !34
  %70 = load double, ptr %15, align 8, !invariant.load !3, !alias.scope !12, !noalias !25
  %71 = fmul double %70, 5.000000e-01
  %72 = fsub double %69, %71
  %73 = fmul double %70, %61
  %74 = fmul double %59, %72
  %75 = fadd double %74, %73
  %76 = getelementptr i8, ptr %24, i64 8
  store double %75, ptr %76, align 8, !alias.scope !18, !noalias !26
  %gep.2 = getelementptr i8, ptr %invariant.gep, i64 16
  %77 = load double, ptr %gep.2, align 8, !invariant.load !3, !alias.scope !16, !noalias !34
  %78 = load double, ptr %16, align 8, !invariant.load !3, !alias.scope !12, !noalias !25
  %79 = fmul double %78, 5.000000e-01
  %80 = fsub double %77, %79
  %81 = fmul double %78, %61
  %82 = fmul double %59, %80
  %83 = fadd double %82, %81
  br label %.split9.us

.split9.us:                                       ; preds = %.split, %.split.us.preheader
  %.sink = phi double [ %83, %.split ], [ %52, %.split.us.preheader ]
  %84 = getelementptr i8, ptr %24, i64 16
  store double %.sink, ptr %84, align 8, !alias.scope !18, !noalias !26
  %85 = add nuw nsw i64 %22, 1
  %exitcond.not = icmp eq i64 %85, 14
  br i1 %exitcond.not, label %bitcast_dynamic-update-slice_fusion.406_wrapped.exit, label %21, !llvm.loop !35

bitcast_dynamic-update-slice_fusion.406_wrapped.exit: ; preds = %.split9.us
  ret ptr null
}

; Function Attrs: mustprogress nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none)
declare i64 @llvm.smax.i64(i64, i64) #1

; Function Attrs: mustprogress nocallback nofree nosync nounwind willreturn memory(inaccessiblemem: readwrite)
declare void @llvm.experimental.noalias.scope.decl(metadata) #2

; Function Attrs: nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none)
declare i64 @llvm.umin.i64(i64, i64) #3

attributes #0 = { nofree norecurse nosync nounwind memory(readwrite, target_mem0: none, target_mem1: none) uwtable "frame-pointer"="all" "prefer-vector-width"="256" }
attributes #1 = { mustprogress nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none) }
attributes #2 = { mustprogress nocallback nofree nosync nounwind willreturn memory(inaccessiblemem: readwrite) }
attributes #3 = { nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none) }

!llvm.module.flags = !{!0, !1}
!xla_cpu_memory_region_name = !{!2}

!0 = !{i32 2, !"Debug Info Version", i32 3}
!1 = !{i32 1, !"xla_dylib_index", i64 1}
!2 = !{!"xla_cpu_emitter__loop_fusion_kernel_emitter__hlo_opcode__fusion"}
!3 = !{}
!4 = !{i64 24}
!5 = !{i64 95208}
!6 = !{i64 8}
!7 = !{i64 3110128}
!8 = !{i64 336}
!9 = !{!10}
!10 = distinct !{!10, !11, !"bitcast_dynamic-update-slice_fusion.406_wrapped: argument 0"}
!11 = distinct !{!11, !"bitcast_dynamic-update-slice_fusion.406_wrapped"}
!12 = !{!13}
!13 = distinct !{!13, !11, !"bitcast_dynamic-update-slice_fusion.406_wrapped: argument 1"}
!14 = !{!15}
!15 = distinct !{!15, !11, !"bitcast_dynamic-update-slice_fusion.406_wrapped: argument 3"}
!16 = !{!17}
!17 = distinct !{!17, !11, !"bitcast_dynamic-update-slice_fusion.406_wrapped: argument 4"}
!18 = !{!19}
!19 = distinct !{!19, !11, !"bitcast_dynamic-update-slice_fusion.406_wrapped: argument 5"}
!20 = !{!13, !21, !15, !17, !19}
!21 = distinct !{!21, !11, !"bitcast_dynamic-update-slice_fusion.406_wrapped: argument 2"}
!22 = !{!23}
!23 = distinct !{!23, !24, !"fused_computation_1551_bitcast_5957: argument 0"}
!24 = distinct !{!24, !"fused_computation_1551_bitcast_5957"}
!25 = !{!10, !21, !15, !17, !19}
!26 = !{!10, !13, !21, !15, !17}
!27 = !{!10, !13, !21, !17, !19}
!28 = !{!29}
!29 = distinct !{!29, !30, !"fused_computation_1551_bitcast_5957: argument 0"}
!30 = distinct !{!30, !"fused_computation_1551_bitcast_5957"}
!31 = !{!32}
!32 = distinct !{!32, !33, !"fused_computation_1551_bitcast_5957: argument 0"}
!33 = distinct !{!33, !"fused_computation_1551_bitcast_5957"}
!34 = !{!10, !13, !21, !15, !19}
!35 = distinct !{!35, !36}
!36 = !{!"llvm.loop.unroll.disable"}
