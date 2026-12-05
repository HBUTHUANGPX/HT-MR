; ModuleID = '__compute_module_multiply_add_fusion.1_kernel_module'
source_filename = "__compute_module_multiply_add_fusion.1_kernel_module"
target datalayout = "e-m:e-p270:32:32-p271:32:32-p272:64:64-i64:64-i128:128-f80:128-n8:16:32:64-S128"
target triple = "x86_64-unknown-linux-gnu"

; Function Attrs: nofree norecurse nosync nounwind memory(readwrite, target_mem0: none, target_mem1: none) uwtable
define noalias noundef ptr @multiply_add_fusion.1(ptr readonly captures(none) %0) local_unnamed_addr #0 {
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
  %10 = getelementptr inbounds nuw double, ptr %7, i64 %index
  %wide.load = load <4 x double>, ptr %10, align 8, !invariant.load !3, !alias.scope !11, !noalias !15
  %11 = fcmp ogt <4 x double> %wide.load, splat (double 0x3D719799812DEA11)
  %12 = getelementptr inbounds nuw double, ptr %5, i64 %index
  %wide.load2 = load <4 x double>, ptr %12, align 8, !invariant.load !3, !alias.scope !9, !noalias !16
  %13 = tail call <4 x double> @llvm.maximum.v4f64(<4 x double> %wide.load2, <4 x double> zeroinitializer)
  %14 = tail call nsz <4 x double> @llvm.minimum.v4f64(<4 x double> %13, <4 x double> splat (double 1.000000e+00))
  %15 = select <4 x i1> %11, <4 x double> %14, <4 x double> zeroinitializer
  %16 = mul nuw nsw i64 %index, 3
  %17 = getelementptr inbounds nuw double, ptr %3, i64 %16
  %wide.vec = load <12 x double>, ptr %17, align 8, !alias.scope !6, !noalias !17
  %strided.vec = shufflevector <12 x double> %wide.vec, <12 x double> poison, <4 x i32> <i32 0, i32 3, i32 6, i32 9>
  %strided.vec3 = shufflevector <12 x double> %wide.vec, <12 x double> poison, <4 x i32> <i32 1, i32 4, i32 7, i32 10>
  %strided.vec4 = shufflevector <12 x double> %wide.vec, <12 x double> poison, <4 x i32> <i32 2, i32 5, i32 8, i32 11>
  %18 = getelementptr inbounds nuw double, ptr %9, i64 %16
  %wide.vec5 = load <12 x double>, ptr %18, align 8, !invariant.load !3, !alias.scope !13, !noalias !18
  %strided.vec6 = shufflevector <12 x double> %wide.vec5, <12 x double> poison, <4 x i32> <i32 0, i32 3, i32 6, i32 9>
  %strided.vec7 = shufflevector <12 x double> %wide.vec5, <12 x double> poison, <4 x i32> <i32 1, i32 4, i32 7, i32 10>
  %19 = fmul <4 x double> %15, %strided.vec
  %20 = fadd <4 x double> %strided.vec6, %19
  %21 = fmul <4 x double> %15, %strided.vec3
  %22 = fadd <4 x double> %strided.vec7, %21
  %23 = fmul <4 x double> %15, %strided.vec4
  %24 = shufflevector <4 x double> %20, <4 x double> %22, <8 x i32> <i32 0, i32 1, i32 2, i32 3, i32 4, i32 5, i32 6, i32 7>
  %25 = shufflevector <12 x double> %wide.vec5, <12 x double> poison, <8 x i32> <i32 2, i32 5, i32 8, i32 11, i32 poison, i32 poison, i32 poison, i32 poison>
  %26 = shufflevector <4 x double> %23, <4 x double> poison, <8 x i32> <i32 0, i32 1, i32 2, i32 3, i32 poison, i32 poison, i32 poison, i32 poison>
  %27 = fadd <8 x double> %25, %26
  %interleaved.vec = shufflevector <8 x double> %24, <8 x double> %27, <12 x i32> <i32 0, i32 4, i32 8, i32 1, i32 5, i32 9, i32 2, i32 6, i32 10, i32 3, i32 7, i32 11>
  store <12 x double> %interleaved.vec, ptr %17, align 8, !alias.scope !6, !noalias !17
  %index.next = add nuw i64 %index, 4
  %28 = icmp eq i64 %index.next, 544
  br i1 %28, label %scalar.ph, label %vector.body, !llvm.loop !19

scalar.ph:                                        ; preds = %vector.body, %scalar.ph
  %29 = phi i64 [ %59, %scalar.ph ], [ 544, %vector.body ]
  %30 = getelementptr inbounds nuw double, ptr %7, i64 %29
  %31 = load double, ptr %30, align 8, !invariant.load !3, !alias.scope !11, !noalias !15
  %32 = fcmp ogt double %31, 0x3D719799812DEA11
  %33 = getelementptr inbounds nuw double, ptr %5, i64 %29
  %34 = load double, ptr %33, align 8, !invariant.load !3, !alias.scope !9, !noalias !16
  %35 = tail call double @llvm.maximum.f64(double %34, double 0.000000e+00)
  %36 = tail call nsz double @llvm.minimum.f64(double %35, double 1.000000e+00)
  %37 = select i1 %32, double %36, double 0.000000e+00
  %38 = mul nuw nsw i64 %29, 3
  %39 = getelementptr inbounds nuw double, ptr %3, i64 %38
  %40 = load double, ptr %39, align 8, !alias.scope !6, !noalias !17
  %41 = getelementptr inbounds nuw double, ptr %9, i64 %38
  %42 = load double, ptr %41, align 8, !invariant.load !3, !alias.scope !13, !noalias !18
  %43 = fmul double %37, %40
  %44 = fadd double %42, %43
  store double %44, ptr %39, align 8, !alias.scope !6, !noalias !17
  %45 = add nuw nsw i64 %38, 1
  %46 = getelementptr inbounds nuw double, ptr %3, i64 %45
  %47 = load double, ptr %46, align 8, !alias.scope !6, !noalias !17
  %48 = getelementptr inbounds nuw double, ptr %9, i64 %45
  %49 = load double, ptr %48, align 8, !invariant.load !3, !alias.scope !13, !noalias !18
  %50 = fmul double %37, %47
  %51 = fadd double %49, %50
  store double %51, ptr %46, align 8, !alias.scope !6, !noalias !17
  %52 = add nuw nsw i64 %38, 2
  %53 = getelementptr inbounds nuw double, ptr %3, i64 %52
  %54 = load double, ptr %53, align 8, !alias.scope !6, !noalias !17
  %55 = getelementptr inbounds nuw double, ptr %9, i64 %52
  %56 = load double, ptr %55, align 8, !invariant.load !3, !alias.scope !13, !noalias !18
  %57 = fmul double %37, %54
  %58 = fadd double %56, %57
  store double %58, ptr %53, align 8, !alias.scope !6, !noalias !17
  %59 = add nuw nsw i64 %29, 1
  %exitcond.not = icmp eq i64 %59, 545
  br i1 %exitcond.not, label %multiply_add_fusion.1_wrapped.exit, label %scalar.ph, !llvm.loop !23

multiply_add_fusion.1_wrapped.exit:               ; preds = %scalar.ph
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
!1 = !{i32 1, !"xla_dylib_index", i64 7}
!2 = !{!"xla_cpu_emitter__loop_fusion_kernel_emitter__hlo_opcode__fusion"}
!3 = !{}
!4 = !{i64 13080}
!5 = !{i64 4360}
!6 = !{!7}
!7 = distinct !{!7, !8, !"multiply_add_fusion.1_wrapped: argument 0"}
!8 = distinct !{!8, !"multiply_add_fusion.1_wrapped"}
!9 = !{!10}
!10 = distinct !{!10, !8, !"multiply_add_fusion.1_wrapped: argument 1"}
!11 = !{!12}
!12 = distinct !{!12, !8, !"multiply_add_fusion.1_wrapped: argument 2"}
!13 = !{!14}
!14 = distinct !{!14, !8, !"multiply_add_fusion.1_wrapped: argument 3"}
!15 = !{!7, !10, !14}
!16 = !{!7, !12, !14}
!17 = !{!10, !12, !14}
!18 = !{!7, !10, !12}
!19 = distinct !{!19, !20, !21, !22}
!20 = !{!"llvm.loop.unroll.disable"}
!21 = !{!"llvm.loop.isvectorized", i32 1}
!22 = !{!"llvm.loop.unroll.runtime.disable"}
!23 = distinct !{!23, !20, !21}
