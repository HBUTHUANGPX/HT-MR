; ModuleID = '__compute_module_sqrt_add_fusion_kernel_module'
source_filename = "__compute_module_sqrt_add_fusion_kernel_module"
target datalayout = "e-m:e-p270:32:32-p271:32:32-p272:64:64-i64:64-i128:128-f80:128-n8:16:32:64-S128"
target triple = "x86_64-unknown-linux-gnu"

; Function Attrs: nofree norecurse nosync nounwind memory(readwrite, target_mem0: none, target_mem1: none) uwtable
define noalias noundef ptr @sqrt_add_fusion(ptr readonly captures(none) %0) local_unnamed_addr #0 {
vector.ph:
  %1 = getelementptr inbounds nuw i8, ptr %0, i64 24
  %2 = load ptr, ptr %1, align 8, !invariant.load !3
  %3 = load ptr, ptr %2, align 8, !invariant.load !3, !dereferenceable !4
  %4 = getelementptr inbounds nuw i8, ptr %2, i64 16
  %5 = load ptr, ptr %4, align 8, !invariant.load !3, !dereferenceable !5
  %6 = getelementptr inbounds nuw i8, ptr %2, i64 32
  %7 = load ptr, ptr %6, align 8, !invariant.load !3, !dereferenceable !5
  %8 = getelementptr inbounds nuw i8, ptr %2, i64 48
  %9 = load ptr, ptr %8, align 8, !invariant.load !3, !dereferenceable !4
  tail call void @llvm.experimental.noalias.scope.decl(metadata !6)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !9)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !11)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !13)
  br label %vector.body

vector.body:                                      ; preds = %vector.body, %vector.ph
  %index = phi i64 [ 0, %vector.ph ], [ %index.next, %vector.body ]
  %10 = mul nuw nsw i64 %index, 3
  %11 = getelementptr inbounds nuw double, ptr %5, i64 %10
  %wide.vec = load <12 x double>, ptr %11, align 8, !invariant.load !3, !alias.scope !9, !noalias !15
  %12 = getelementptr inbounds nuw double, ptr %7, i64 %10
  %wide.vec4 = load <12 x double>, ptr %12, align 8, !invariant.load !3, !alias.scope !11, !noalias !16
  %13 = fsub <12 x double> %wide.vec, %wide.vec4
  %14 = fmul <12 x double> %13, %13
  %15 = shufflevector <12 x double> %14, <12 x double> poison, <4 x i32> <i32 0, i32 3, i32 6, i32 9>
  %16 = fsub <12 x double> %wide.vec, %wide.vec4
  %17 = fmul <12 x double> %16, %16
  %18 = shufflevector <12 x double> %17, <12 x double> poison, <4 x i32> <i32 1, i32 4, i32 7, i32 10>
  %19 = fadd reassoc <4 x double> %15, %18
  %20 = fsub <12 x double> %wide.vec, %wide.vec4
  %21 = fmul <12 x double> %20, %20
  %22 = shufflevector <12 x double> %21, <12 x double> poison, <4 x i32> <i32 2, i32 5, i32 8, i32 11>
  %23 = fadd reassoc <4 x double> %19, %22
  %24 = tail call <4 x double> @llvm.maximum.v4f64(<4 x double> %23, <4 x double> splat (double 1.000000e-18))
  %25 = tail call <4 x double> @llvm.sqrt.v4f64(<4 x double> %24)
  %26 = getelementptr inbounds nuw double, ptr %3, i64 %index
  %wide.load = load <4 x double>, ptr %26, align 8, !invariant.load !3, !alias.scope !6, !noalias !17
  %27 = fadd <4 x double> %25, %wide.load
  %28 = getelementptr inbounds nuw double, ptr %9, i64 %index
  store <4 x double> %27, ptr %28, align 8, !alias.scope !13, !noalias !18
  %index.next = add nuw i64 %index, 4
  %29 = icmp eq i64 %index.next, 544
  br i1 %29, label %scalar.ph, label %vector.body, !llvm.loop !19

scalar.ph:                                        ; preds = %vector.body, %scalar.ph
  %30 = phi i64 [ %60, %scalar.ph ], [ 544, %vector.body ]
  %31 = mul nuw nsw i64 %30, 3
  %32 = getelementptr inbounds nuw double, ptr %5, i64 %31
  %33 = load double, ptr %32, align 8, !invariant.load !3, !alias.scope !9, !noalias !15
  %34 = getelementptr inbounds nuw double, ptr %7, i64 %31
  %35 = load double, ptr %34, align 8, !invariant.load !3, !alias.scope !11, !noalias !16
  %36 = fsub double %33, %35
  %37 = fmul double %36, %36
  %38 = add nuw nsw i64 %31, 1
  %39 = getelementptr inbounds nuw double, ptr %5, i64 %38
  %40 = load double, ptr %39, align 8, !invariant.load !3, !alias.scope !9, !noalias !15
  %41 = getelementptr inbounds nuw double, ptr %7, i64 %38
  %42 = load double, ptr %41, align 8, !invariant.load !3, !alias.scope !11, !noalias !16
  %43 = fsub double %40, %42
  %44 = fmul double %43, %43
  %45 = fadd reassoc double %37, %44
  %46 = add nuw nsw i64 %31, 2
  %47 = getelementptr inbounds nuw double, ptr %5, i64 %46
  %48 = load double, ptr %47, align 8, !invariant.load !3, !alias.scope !9, !noalias !15
  %49 = getelementptr inbounds nuw double, ptr %7, i64 %46
  %50 = load double, ptr %49, align 8, !invariant.load !3, !alias.scope !11, !noalias !16
  %51 = fsub double %48, %50
  %52 = fmul double %51, %51
  %53 = fadd reassoc double %45, %52
  %54 = tail call double @llvm.maximum.f64(double %53, double 1.000000e-18)
  %55 = tail call double @llvm.sqrt.f64(double %54)
  %56 = getelementptr inbounds nuw double, ptr %3, i64 %30
  %57 = load double, ptr %56, align 8, !invariant.load !3, !alias.scope !6, !noalias !17
  %58 = fadd double %55, %57
  %59 = getelementptr inbounds nuw double, ptr %9, i64 %30
  store double %58, ptr %59, align 8, !alias.scope !13, !noalias !18
  %60 = add nuw nsw i64 %30, 1
  %exitcond.not = icmp eq i64 %60, 545
  br i1 %exitcond.not, label %sqrt_add_fusion_wrapped.exit, label %scalar.ph, !llvm.loop !23

sqrt_add_fusion_wrapped.exit:                     ; preds = %scalar.ph
  ret ptr null
}

; Function Attrs: mustprogress nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none)
declare double @llvm.maximum.f64(double, double) #1

; Function Attrs: mustprogress nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none)
declare double @llvm.sqrt.f64(double) #1

; Function Attrs: mustprogress nocallback nofree nosync nounwind willreturn memory(inaccessiblemem: readwrite)
declare void @llvm.experimental.noalias.scope.decl(metadata) #2

; Function Attrs: nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none)
declare <4 x double> @llvm.maximum.v4f64(<4 x double>, <4 x double>) #3

; Function Attrs: nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none)
declare <4 x double> @llvm.sqrt.v4f64(<4 x double>) #3

attributes #0 = { nofree norecurse nosync nounwind memory(readwrite, target_mem0: none, target_mem1: none) uwtable "frame-pointer"="all" "prefer-vector-width"="256" }
attributes #1 = { mustprogress nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none) }
attributes #2 = { mustprogress nocallback nofree nosync nounwind willreturn memory(inaccessiblemem: readwrite) }
attributes #3 = { nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none) }

!llvm.module.flags = !{!0, !1}
!xla_cpu_memory_region_name = !{!2}

!0 = !{i32 2, !"Debug Info Version", i32 3}
!1 = !{i32 1, !"xla_dylib_index", i64 14}
!2 = !{!"xla_cpu_emitter__loop_fusion_kernel_emitter__hlo_opcode__fusion"}
!3 = !{}
!4 = !{i64 4360}
!5 = !{i64 13080}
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
!19 = distinct !{!19, !20, !21, !22}
!20 = !{!"llvm.loop.unroll.disable"}
!21 = !{!"llvm.loop.isvectorized", i32 1}
!22 = !{!"llvm.loop.unroll.runtime.disable"}
!23 = distinct !{!23, !20, !21}
