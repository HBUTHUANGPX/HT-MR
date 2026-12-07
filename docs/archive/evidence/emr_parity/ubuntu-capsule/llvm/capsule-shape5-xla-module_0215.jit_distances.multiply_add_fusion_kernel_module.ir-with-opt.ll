; ModuleID = '__compute_module_multiply_add_fusion_kernel_module'
source_filename = "__compute_module_multiply_add_fusion_kernel_module"
target datalayout = "e-m:e-p270:32:32-p271:32:32-p272:64:64-i64:64-i128:128-f80:128-n8:16:32:64-S128"
target triple = "x86_64-unknown-linux-gnu"

; Function Attrs: nofree norecurse nosync nounwind memory(readwrite, target_mem0: none, target_mem1: none) uwtable
define noalias noundef ptr @multiply_add_fusion(ptr readonly captures(none) %0) local_unnamed_addr #0 {
  %2 = getelementptr inbounds nuw i8, ptr %0, i64 24
  %3 = load ptr, ptr %2, align 8, !invariant.load !3
  %4 = load ptr, ptr %3, align 8, !invariant.load !3, !dereferenceable !4
  %5 = getelementptr inbounds nuw i8, ptr %3, i64 16
  %6 = load ptr, ptr %5, align 8, !invariant.load !3, !dereferenceable !5
  %7 = getelementptr inbounds nuw i8, ptr %3, i64 32
  %8 = load ptr, ptr %7, align 8, !invariant.load !3, !dereferenceable !5
  %9 = getelementptr inbounds nuw i8, ptr %3, i64 48
  %10 = load ptr, ptr %9, align 8, !invariant.load !3, !dereferenceable !5
  %11 = getelementptr inbounds nuw i8, ptr %3, i64 64
  %12 = load ptr, ptr %11, align 8, !invariant.load !3, !dereferenceable !5
  %13 = getelementptr inbounds nuw i8, ptr %3, i64 80
  %14 = load ptr, ptr %13, align 8, !invariant.load !3, !dereferenceable !5
  %15 = getelementptr inbounds nuw i8, ptr %3, i64 96
  %16 = load ptr, ptr %15, align 8, !invariant.load !3, !dereferenceable !5
  %17 = getelementptr inbounds nuw i8, ptr %3, i64 112
  %18 = load ptr, ptr %17, align 8, !invariant.load !3, !dereferenceable !5
  %19 = getelementptr inbounds nuw i8, ptr %3, i64 128
  %20 = load ptr, ptr %19, align 8, !invariant.load !3, !dereferenceable !4
  tail call void @llvm.experimental.noalias.scope.decl(metadata !6)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !9)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !11)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !13)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !15)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !17)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !19)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !21)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !23)
  br label %21

21:                                               ; preds = %1, %21
  %22 = phi i64 [ 0, %1 ], [ %78, %21 ]
  %23 = getelementptr inbounds nuw double, ptr %14, i64 %22
  %24 = load double, ptr %23, align 8, !invariant.load !3, !alias.scope !17, !noalias !25
  %25 = getelementptr inbounds nuw double, ptr %16, i64 %22
  %26 = load double, ptr %25, align 8, !invariant.load !3, !alias.scope !19, !noalias !26
  %27 = getelementptr inbounds nuw double, ptr %18, i64 %22
  %28 = load double, ptr %27, align 8, !invariant.load !3, !alias.scope !21, !noalias !27
  %29 = fmul double %26, %28
  %30 = fmul double %24, %24
  %31 = fsub double %29, %30
  %32 = getelementptr inbounds nuw double, ptr %12, i64 %22
  %33 = load double, ptr %32, align 8, !invariant.load !3, !alias.scope !15, !noalias !28
  %34 = getelementptr inbounds nuw double, ptr %8, i64 %22
  %35 = load double, ptr %34, align 8, !invariant.load !3, !alias.scope !11, !noalias !29
  %36 = fcmp ogt double %31, 0x3D719799812DEA11
  %37 = tail call double @llvm.maximum.f64(double %33, double 0.000000e+00)
  %38 = tail call nsz double @llvm.minimum.f64(double %37, double 1.000000e+00)
  %39 = getelementptr inbounds nuw double, ptr %10, i64 %22
  %40 = load double, ptr %39, align 8, !invariant.load !3, !alias.scope !13, !noalias !30
  %41 = fcmp ogt double %28, 0x3D719799812DEA11
  %42 = select i1 %41, double %35, double 0.000000e+00
  %43 = tail call double @llvm.maximum.f64(double %42, double 0.000000e+00)
  %44 = tail call double @llvm.minimum.f64(double %43, double 1.000000e+00)
  %45 = select i1 %36, double %38, double 0.000000e+00
  %46 = tail call double @llvm.maximum.f64(double %40, double 0.000000e+00)
  %47 = tail call nsz double @llvm.minimum.f64(double %46, double 1.000000e+00)
  %48 = fcmp une double %42, %44
  %49 = getelementptr inbounds nuw double, ptr %6, i64 %22
  %50 = load double, ptr %49, align 8, !invariant.load !3, !alias.scope !9, !noalias !31
  %51 = fcmp ogt double %26, 0x3D719799812DEA11
  %52 = select i1 %41, double %45, double %47
  %53 = tail call double @llvm.maximum.f64(double %50, double 0.000000e+00)
  %54 = tail call nsz double @llvm.minimum.f64(double %53, double 1.000000e+00)
  %55 = select i1 %48, double %54, double %52
  %56 = select i1 %51, double %55, double 0.000000e+00
  %57 = mul nuw nsw i64 %22, 3
  %58 = getelementptr inbounds nuw double, ptr %4, i64 %57
  %59 = load double, ptr %58, align 8, !alias.scope !6, !noalias !32
  %60 = getelementptr inbounds nuw double, ptr %20, i64 %57
  %61 = load double, ptr %60, align 8, !invariant.load !3, !alias.scope !23, !noalias !33
  %62 = fmul double %56, %59
  %63 = fadd double %61, %62
  store double %63, ptr %58, align 8, !alias.scope !6, !noalias !32
  %64 = add nuw nsw i64 %57, 1
  %65 = getelementptr inbounds nuw double, ptr %4, i64 %64
  %66 = load double, ptr %65, align 8, !alias.scope !6, !noalias !32
  %67 = getelementptr inbounds nuw double, ptr %20, i64 %64
  %68 = load double, ptr %67, align 8, !invariant.load !3, !alias.scope !23, !noalias !33
  %69 = fmul double %56, %66
  %70 = fadd double %68, %69
  store double %70, ptr %65, align 8, !alias.scope !6, !noalias !32
  %71 = add nuw nsw i64 %57, 2
  %72 = getelementptr inbounds nuw double, ptr %4, i64 %71
  %73 = load double, ptr %72, align 8, !alias.scope !6, !noalias !32
  %74 = getelementptr inbounds nuw double, ptr %20, i64 %71
  %75 = load double, ptr %74, align 8, !invariant.load !3, !alias.scope !23, !noalias !33
  %76 = fmul double %56, %73
  %77 = fadd double %75, %76
  store double %77, ptr %72, align 8, !alias.scope !6, !noalias !32
  %78 = add nuw nsw i64 %22, 1
  %exitcond.not = icmp eq i64 %78, 5
  br i1 %exitcond.not, label %multiply_add_fusion_wrapped.exit, label %21, !llvm.loop !34

multiply_add_fusion_wrapped.exit:                 ; preds = %21
  ret ptr null
}

; Function Attrs: mustprogress nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none)
declare double @llvm.maximum.f64(double, double) #1

; Function Attrs: mustprogress nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none)
declare double @llvm.minimum.f64(double, double) #1

; Function Attrs: mustprogress nocallback nofree nosync nounwind willreturn memory(inaccessiblemem: readwrite)
declare void @llvm.experimental.noalias.scope.decl(metadata) #2

attributes #0 = { nofree norecurse nosync nounwind memory(readwrite, target_mem0: none, target_mem1: none) uwtable "frame-pointer"="all" "prefer-vector-width"="256" }
attributes #1 = { mustprogress nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none) }
attributes #2 = { mustprogress nocallback nofree nosync nounwind willreturn memory(inaccessiblemem: readwrite) }

!llvm.module.flags = !{!0, !1}
!xla_cpu_memory_region_name = !{!2}

!0 = !{i32 2, !"Debug Info Version", i32 3}
!1 = !{i32 1, !"xla_dylib_index", i64 6}
!2 = !{!"xla_cpu_emitter__loop_fusion_kernel_emitter__hlo_opcode__fusion"}
!3 = !{}
!4 = !{i64 120}
!5 = !{i64 40}
!6 = !{!7}
!7 = distinct !{!7, !8, !"multiply_add_fusion_wrapped: argument 0"}
!8 = distinct !{!8, !"multiply_add_fusion_wrapped"}
!9 = !{!10}
!10 = distinct !{!10, !8, !"multiply_add_fusion_wrapped: argument 1"}
!11 = !{!12}
!12 = distinct !{!12, !8, !"multiply_add_fusion_wrapped: argument 2"}
!13 = !{!14}
!14 = distinct !{!14, !8, !"multiply_add_fusion_wrapped: argument 3"}
!15 = !{!16}
!16 = distinct !{!16, !8, !"multiply_add_fusion_wrapped: argument 4"}
!17 = !{!18}
!18 = distinct !{!18, !8, !"multiply_add_fusion_wrapped: argument 5"}
!19 = !{!20}
!20 = distinct !{!20, !8, !"multiply_add_fusion_wrapped: argument 6"}
!21 = !{!22}
!22 = distinct !{!22, !8, !"multiply_add_fusion_wrapped: argument 7"}
!23 = !{!24}
!24 = distinct !{!24, !8, !"multiply_add_fusion_wrapped: argument 8"}
!25 = !{!7, !10, !12, !14, !16, !20, !22, !24}
!26 = !{!7, !10, !12, !14, !16, !18, !22, !24}
!27 = !{!7, !10, !12, !14, !16, !18, !20, !24}
!28 = !{!7, !10, !12, !14, !18, !20, !22, !24}
!29 = !{!7, !10, !14, !16, !18, !20, !22, !24}
!30 = !{!7, !10, !12, !16, !18, !20, !22, !24}
!31 = !{!7, !12, !14, !16, !18, !20, !22, !24}
!32 = !{!10, !12, !14, !16, !18, !20, !22, !24}
!33 = !{!7, !10, !12, !14, !16, !18, !20, !22}
!34 = distinct !{!34, !35}
!35 = !{!"llvm.loop.unroll.disable"}
