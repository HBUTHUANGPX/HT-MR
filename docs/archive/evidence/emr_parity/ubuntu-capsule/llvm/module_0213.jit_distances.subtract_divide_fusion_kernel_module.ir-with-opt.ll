; ModuleID = '__compute_module_subtract_divide_fusion_kernel_module'
source_filename = "__compute_module_subtract_divide_fusion_kernel_module"
target datalayout = "e-m:e-p270:32:32-p271:32:32-p272:64:64-i64:64-i128:128-f80:128-n8:16:32:64-S128"
target triple = "x86_64-unknown-linux-gnu"

; Function Attrs: nofree norecurse nosync nounwind memory(readwrite, target_mem0: none, target_mem1: none) uwtable
define noalias noundef ptr @subtract_divide_fusion(ptr readonly captures(none) %0) local_unnamed_addr #0 {
vector.ph:
  %1 = getelementptr inbounds nuw i8, ptr %0, i64 24
  %2 = load ptr, ptr %1, align 8, !invariant.load !3
  %3 = load ptr, ptr %2, align 8, !invariant.load !3, !dereferenceable !4
  %4 = getelementptr inbounds nuw i8, ptr %2, i64 16
  %5 = load ptr, ptr %4, align 8, !invariant.load !3, !dereferenceable !4
  %6 = getelementptr inbounds nuw i8, ptr %2, i64 32
  %7 = load ptr, ptr %6, align 8, !invariant.load !3, !dereferenceable !4
  %8 = getelementptr inbounds nuw i8, ptr %2, i64 48
  %9 = load ptr, ptr %8, align 8, !invariant.load !3, !dereferenceable !4
  %10 = getelementptr inbounds nuw i8, ptr %2, i64 64
  %11 = load ptr, ptr %10, align 8, !invariant.load !3, !dereferenceable !4
  tail call void @llvm.experimental.noalias.scope.decl(metadata !5)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !8)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !10)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !12)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !14)
  br label %vector.body

vector.body:                                      ; preds = %vector.body, %vector.ph
  %index = phi i64 [ 0, %vector.ph ], [ %index.next.1, %vector.body ]
  %12 = getelementptr inbounds nuw double, ptr %11, i64 %index
  %wide.load = load <4 x double>, ptr %12, align 8, !invariant.load !3, !alias.scope !14, !noalias !16
  %13 = fcmp ogt <4 x double> %wide.load, splat (double 0x3D719799812DEA11)
  %14 = getelementptr inbounds nuw double, ptr %7, i64 %index
  %wide.load1 = load <4 x double>, ptr %14, align 8, !invariant.load !3, !alias.scope !10, !noalias !17
  %15 = tail call <4 x double> @llvm.maximum.v4f64(<4 x double> %wide.load1, <4 x double> zeroinitializer)
  %16 = tail call nsz <4 x double> @llvm.minimum.v4f64(<4 x double> %15, <4 x double> splat (double 1.000000e+00))
  %17 = select <4 x i1> %13, <4 x double> %16, <4 x double> zeroinitializer
  %18 = getelementptr inbounds nuw double, ptr %5, i64 %index
  %wide.load2 = load <4 x double>, ptr %18, align 8, !invariant.load !3, !alias.scope !8, !noalias !18
  %19 = fmul <4 x double> %wide.load2, %17
  %20 = getelementptr inbounds nuw double, ptr %3, i64 %index
  %wide.load3 = load <4 x double>, ptr %20, align 8, !alias.scope !5, !noalias !19
  %21 = getelementptr inbounds nuw double, ptr %9, i64 %index
  %wide.load4 = load <4 x double>, ptr %21, align 8, !invariant.load !3, !alias.scope !12, !noalias !20
  %22 = fcmp ogt <4 x double> %wide.load4, splat (double 0x3D719799812DEA11)
  %23 = fsub <4 x double> %19, %wide.load3
  %24 = select <4 x i1> %22, <4 x double> %wide.load4, <4 x double> splat (double 1.000000e+00)
  %25 = fdiv <4 x double> %23, %24
  store <4 x double> %25, ptr %20, align 8, !alias.scope !5, !noalias !19
  %index.next = or disjoint i64 %index, 4
  %26 = getelementptr inbounds nuw double, ptr %11, i64 %index.next
  %wide.load.1 = load <4 x double>, ptr %26, align 8, !invariant.load !3, !alias.scope !14, !noalias !16
  %27 = fcmp ogt <4 x double> %wide.load.1, splat (double 0x3D719799812DEA11)
  %28 = getelementptr inbounds nuw double, ptr %7, i64 %index.next
  %wide.load1.1 = load <4 x double>, ptr %28, align 8, !invariant.load !3, !alias.scope !10, !noalias !17
  %29 = tail call <4 x double> @llvm.maximum.v4f64(<4 x double> %wide.load1.1, <4 x double> zeroinitializer)
  %30 = tail call nsz <4 x double> @llvm.minimum.v4f64(<4 x double> %29, <4 x double> splat (double 1.000000e+00))
  %31 = select <4 x i1> %27, <4 x double> %30, <4 x double> zeroinitializer
  %32 = getelementptr inbounds nuw double, ptr %5, i64 %index.next
  %wide.load2.1 = load <4 x double>, ptr %32, align 8, !invariant.load !3, !alias.scope !8, !noalias !18
  %33 = fmul <4 x double> %wide.load2.1, %31
  %34 = getelementptr inbounds nuw double, ptr %3, i64 %index.next
  %wide.load3.1 = load <4 x double>, ptr %34, align 8, !alias.scope !5, !noalias !19
  %35 = getelementptr inbounds nuw double, ptr %9, i64 %index.next
  %wide.load4.1 = load <4 x double>, ptr %35, align 8, !invariant.load !3, !alias.scope !12, !noalias !20
  %36 = fcmp ogt <4 x double> %wide.load4.1, splat (double 0x3D719799812DEA11)
  %37 = fsub <4 x double> %33, %wide.load3.1
  %38 = select <4 x i1> %36, <4 x double> %wide.load4.1, <4 x double> splat (double 1.000000e+00)
  %39 = fdiv <4 x double> %37, %38
  store <4 x double> %39, ptr %34, align 8, !alias.scope !5, !noalias !19
  %index.next.1 = add nuw nsw i64 %index, 8
  %40 = icmp eq i64 %index.next.1, 544
  br i1 %40, label %scalar.ph, label %vector.body, !llvm.loop !21

scalar.ph:                                        ; preds = %vector.body
  %41 = getelementptr inbounds nuw i8, ptr %11, i64 4352
  %42 = load double, ptr %41, align 8, !invariant.load !3, !alias.scope !14, !noalias !16
  %43 = fcmp ogt double %42, 0x3D719799812DEA11
  %44 = getelementptr inbounds nuw i8, ptr %7, i64 4352
  %45 = load double, ptr %44, align 8, !invariant.load !3, !alias.scope !10, !noalias !17
  %46 = tail call double @llvm.maximum.f64(double %45, double 0.000000e+00)
  %47 = tail call nsz double @llvm.minimum.f64(double %46, double 1.000000e+00)
  %48 = select i1 %43, double %47, double 0.000000e+00
  %49 = getelementptr inbounds nuw i8, ptr %5, i64 4352
  %50 = load double, ptr %49, align 8, !invariant.load !3, !alias.scope !8, !noalias !18
  %51 = fmul double %50, %48
  %52 = getelementptr inbounds nuw i8, ptr %3, i64 4352
  %53 = load double, ptr %52, align 8, !alias.scope !5, !noalias !19
  %54 = getelementptr inbounds nuw i8, ptr %9, i64 4352
  %55 = load double, ptr %54, align 8, !invariant.load !3, !alias.scope !12, !noalias !20
  %56 = fcmp ogt double %55, 0x3D719799812DEA11
  %57 = fsub double %51, %53
  %58 = select i1 %56, double %55, double 1.000000e+00
  %59 = fdiv double %57, %58
  store double %59, ptr %52, align 8, !alias.scope !5, !noalias !19
  ret ptr null
}

; Function Attrs: mustprogress nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none)
declare double @llvm.maximum.f64(double, double) #1

; Function Attrs: mustprogress nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none)
declare double @llvm.minimum.f64(double, double) #1

; Function Attrs: mustprogress nocallback nofree nosync nounwind willreturn memory(inaccessiblemem: readwrite)
declare void @llvm.experimental.noalias.scope.decl(metadata) #2

; Function Attrs: nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none)
declare <4 x double> @llvm.maximum.v4f64(<4 x double>, <4 x double>) #3

; Function Attrs: nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none)
declare <4 x double> @llvm.minimum.v4f64(<4 x double>, <4 x double>) #3

attributes #0 = { nofree norecurse nosync nounwind memory(readwrite, target_mem0: none, target_mem1: none) uwtable "frame-pointer"="all" "prefer-vector-width"="256" }
attributes #1 = { mustprogress nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none) }
attributes #2 = { mustprogress nocallback nofree nosync nounwind willreturn memory(inaccessiblemem: readwrite) }
attributes #3 = { nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none) }

!llvm.module.flags = !{!0, !1}
!xla_cpu_memory_region_name = !{!2}

!0 = !{i32 2, !"Debug Info Version", i32 3}
!1 = !{i32 1, !"xla_dylib_index", i64 15}
!2 = !{!"xla_cpu_emitter__loop_fusion_kernel_emitter__hlo_opcode__fusion"}
!3 = !{}
!4 = !{i64 4360}
!5 = !{!6}
!6 = distinct !{!6, !7, !"subtract_divide_fusion_wrapped: argument 0"}
!7 = distinct !{!7, !"subtract_divide_fusion_wrapped"}
!8 = !{!9}
!9 = distinct !{!9, !7, !"subtract_divide_fusion_wrapped: argument 1"}
!10 = !{!11}
!11 = distinct !{!11, !7, !"subtract_divide_fusion_wrapped: argument 2"}
!12 = !{!13}
!13 = distinct !{!13, !7, !"subtract_divide_fusion_wrapped: argument 3"}
!14 = !{!15}
!15 = distinct !{!15, !7, !"subtract_divide_fusion_wrapped: argument 4"}
!16 = !{!6, !9, !11, !13}
!17 = !{!6, !9, !13, !15}
!18 = !{!6, !11, !13, !15}
!19 = !{!9, !11, !13, !15}
!20 = !{!6, !9, !11, !15}
!21 = distinct !{!21, !22, !23}
!22 = !{!"llvm.loop.isvectorized", i32 1}
!23 = !{!"llvm.loop.unroll.runtime.disable"}
