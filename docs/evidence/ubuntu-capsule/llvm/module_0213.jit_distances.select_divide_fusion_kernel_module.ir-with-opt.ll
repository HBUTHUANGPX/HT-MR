; ModuleID = '__compute_module_select_divide_fusion_kernel_module'
source_filename = "__compute_module_select_divide_fusion_kernel_module"
target datalayout = "e-m:e-p270:32:32-p271:32:32-p272:64:64-i64:64-i128:128-f80:128-n8:16:32:64-S128"
target triple = "x86_64-unknown-linux-gnu"

; Function Attrs: nofree norecurse nosync nounwind memory(readwrite, target_mem0: none, target_mem1: none) uwtable
define noalias noundef ptr @select_divide_fusion(ptr readonly captures(none) %0) local_unnamed_addr #0 {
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
  %12 = getelementptr inbounds nuw i8, ptr %2, i64 80
  %13 = load ptr, ptr %12, align 8, !invariant.load !3, !dereferenceable !4
  tail call void @llvm.experimental.noalias.scope.decl(metadata !5)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !8)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !10)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !12)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !14)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !16)
  br label %vector.body

vector.body:                                      ; preds = %vector.body, %vector.ph
  %index = phi i64 [ 0, %vector.ph ], [ %index.next.1, %vector.body ]
  %14 = getelementptr inbounds nuw double, ptr %13, i64 %index
  %wide.load = load <4 x double>, ptr %14, align 8, !invariant.load !3, !alias.scope !16, !noalias !18
  %15 = getelementptr inbounds nuw double, ptr %3, i64 %index
  %wide.load1 = load <4 x double>, ptr %15, align 8, !invariant.load !3, !alias.scope !5, !noalias !19
  %16 = fmul <4 x double> %wide.load, %wide.load1
  %17 = getelementptr inbounds nuw double, ptr %7, i64 %index
  %wide.load2 = load <4 x double>, ptr %17, align 8, !invariant.load !3, !alias.scope !10, !noalias !20
  %18 = fmul <4 x double> %wide.load2, %wide.load2
  %19 = fsub <4 x double> %16, %18
  %20 = getelementptr inbounds nuw double, ptr %11, i64 %index
  %wide.load3 = load <4 x double>, ptr %20, align 8, !invariant.load !3, !alias.scope !14, !noalias !21
  %21 = fcmp ogt <4 x double> %19, splat (double 0x3D719799812DEA11)
  %22 = tail call <4 x double> @llvm.maximum.v4f64(<4 x double> %wide.load3, <4 x double> zeroinitializer)
  %23 = tail call nsz <4 x double> @llvm.minimum.v4f64(<4 x double> %22, <4 x double> splat (double 1.000000e+00))
  %24 = getelementptr inbounds nuw double, ptr %9, i64 %index
  %wide.load4 = load <4 x double>, ptr %24, align 8, !invariant.load !3, !alias.scope !12, !noalias !22
  %25 = select <4 x i1> %21, <4 x double> %23, <4 x double> zeroinitializer
  %26 = tail call <4 x double> @llvm.maximum.v4f64(<4 x double> %wide.load4, <4 x double> zeroinitializer)
  %27 = tail call nsz <4 x double> @llvm.minimum.v4f64(<4 x double> %26, <4 x double> splat (double 1.000000e+00))
  %28 = fcmp ogt <4 x double> %wide.load, splat (double 0x3D719799812DEA11)
  %29 = fcmp ogt <4 x double> %wide.load1, splat (double 0x3D719799812DEA11)
  %30 = select <4 x i1> %29, <4 x double> %25, <4 x double> %27
  %31 = select <4 x i1> %28, <4 x double> %30, <4 x double> zeroinitializer
  %32 = fmul <4 x double> %wide.load2, %31
  %33 = getelementptr inbounds nuw double, ptr %5, i64 %index
  %wide.load5 = load <4 x double>, ptr %33, align 8, !alias.scope !8, !noalias !23
  %34 = fadd <4 x double> %wide.load5, %32
  %35 = select <4 x i1> %29, <4 x double> %wide.load1, <4 x double> splat (double 1.000000e+00)
  %36 = fdiv <4 x double> %34, %35
  store <4 x double> %36, ptr %33, align 8, !alias.scope !8, !noalias !23
  %index.next = or disjoint i64 %index, 4
  %37 = getelementptr inbounds nuw double, ptr %13, i64 %index.next
  %wide.load.1 = load <4 x double>, ptr %37, align 8, !invariant.load !3, !alias.scope !16, !noalias !18
  %38 = getelementptr inbounds nuw double, ptr %3, i64 %index.next
  %wide.load1.1 = load <4 x double>, ptr %38, align 8, !invariant.load !3, !alias.scope !5, !noalias !19
  %39 = fmul <4 x double> %wide.load.1, %wide.load1.1
  %40 = getelementptr inbounds nuw double, ptr %7, i64 %index.next
  %wide.load2.1 = load <4 x double>, ptr %40, align 8, !invariant.load !3, !alias.scope !10, !noalias !20
  %41 = fmul <4 x double> %wide.load2.1, %wide.load2.1
  %42 = fsub <4 x double> %39, %41
  %43 = getelementptr inbounds nuw double, ptr %11, i64 %index.next
  %wide.load3.1 = load <4 x double>, ptr %43, align 8, !invariant.load !3, !alias.scope !14, !noalias !21
  %44 = fcmp ogt <4 x double> %42, splat (double 0x3D719799812DEA11)
  %45 = tail call <4 x double> @llvm.maximum.v4f64(<4 x double> %wide.load3.1, <4 x double> zeroinitializer)
  %46 = tail call nsz <4 x double> @llvm.minimum.v4f64(<4 x double> %45, <4 x double> splat (double 1.000000e+00))
  %47 = getelementptr inbounds nuw double, ptr %9, i64 %index.next
  %wide.load4.1 = load <4 x double>, ptr %47, align 8, !invariant.load !3, !alias.scope !12, !noalias !22
  %48 = select <4 x i1> %44, <4 x double> %46, <4 x double> zeroinitializer
  %49 = tail call <4 x double> @llvm.maximum.v4f64(<4 x double> %wide.load4.1, <4 x double> zeroinitializer)
  %50 = tail call nsz <4 x double> @llvm.minimum.v4f64(<4 x double> %49, <4 x double> splat (double 1.000000e+00))
  %51 = fcmp ogt <4 x double> %wide.load.1, splat (double 0x3D719799812DEA11)
  %52 = fcmp ogt <4 x double> %wide.load1.1, splat (double 0x3D719799812DEA11)
  %53 = select <4 x i1> %52, <4 x double> %48, <4 x double> %50
  %54 = select <4 x i1> %51, <4 x double> %53, <4 x double> zeroinitializer
  %55 = fmul <4 x double> %wide.load2.1, %54
  %56 = getelementptr inbounds nuw double, ptr %5, i64 %index.next
  %wide.load5.1 = load <4 x double>, ptr %56, align 8, !alias.scope !8, !noalias !23
  %57 = fadd <4 x double> %wide.load5.1, %55
  %58 = select <4 x i1> %52, <4 x double> %wide.load1.1, <4 x double> splat (double 1.000000e+00)
  %59 = fdiv <4 x double> %57, %58
  store <4 x double> %59, ptr %56, align 8, !alias.scope !8, !noalias !23
  %index.next.1 = add nuw nsw i64 %index, 8
  %60 = icmp eq i64 %index.next.1, 544
  br i1 %60, label %scalar.ph, label %vector.body, !llvm.loop !24

scalar.ph:                                        ; preds = %vector.body
  %61 = getelementptr inbounds nuw i8, ptr %13, i64 4352
  %62 = load double, ptr %61, align 8, !invariant.load !3, !alias.scope !16, !noalias !18
  %63 = getelementptr inbounds nuw i8, ptr %3, i64 4352
  %64 = load double, ptr %63, align 8, !invariant.load !3, !alias.scope !5, !noalias !19
  %65 = fmul double %62, %64
  %66 = getelementptr inbounds nuw i8, ptr %7, i64 4352
  %67 = load double, ptr %66, align 8, !invariant.load !3, !alias.scope !10, !noalias !20
  %68 = fmul double %67, %67
  %69 = fsub double %65, %68
  %70 = getelementptr inbounds nuw i8, ptr %11, i64 4352
  %71 = load double, ptr %70, align 8, !invariant.load !3, !alias.scope !14, !noalias !21
  %72 = fcmp ogt double %69, 0x3D719799812DEA11
  %73 = tail call double @llvm.maximum.f64(double %71, double 0.000000e+00)
  %74 = tail call nsz double @llvm.minimum.f64(double %73, double 1.000000e+00)
  %75 = getelementptr inbounds nuw i8, ptr %9, i64 4352
  %76 = load double, ptr %75, align 8, !invariant.load !3, !alias.scope !12, !noalias !22
  %77 = select i1 %72, double %74, double 0.000000e+00
  %78 = tail call double @llvm.maximum.f64(double %76, double 0.000000e+00)
  %79 = tail call nsz double @llvm.minimum.f64(double %78, double 1.000000e+00)
  %80 = fcmp ogt double %62, 0x3D719799812DEA11
  %81 = fcmp ogt double %64, 0x3D719799812DEA11
  %82 = select i1 %81, double %77, double %79
  %83 = select i1 %80, double %82, double 0.000000e+00
  %84 = fmul double %67, %83
  %85 = getelementptr inbounds nuw i8, ptr %5, i64 4352
  %86 = load double, ptr %85, align 8, !alias.scope !8, !noalias !23
  %87 = fadd double %86, %84
  %88 = select i1 %81, double %64, double 1.000000e+00
  %89 = fdiv double %87, %88
  store double %89, ptr %85, align 8, !alias.scope !8, !noalias !23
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
!1 = !{i32 1, !"xla_dylib_index", i64 11}
!2 = !{!"xla_cpu_emitter__loop_fusion_kernel_emitter__hlo_opcode__fusion"}
!3 = !{}
!4 = !{i64 4360}
!5 = !{!6}
!6 = distinct !{!6, !7, !"select_divide_fusion_wrapped: argument 0"}
!7 = distinct !{!7, !"select_divide_fusion_wrapped"}
!8 = !{!9}
!9 = distinct !{!9, !7, !"select_divide_fusion_wrapped: argument 1"}
!10 = !{!11}
!11 = distinct !{!11, !7, !"select_divide_fusion_wrapped: argument 2"}
!12 = !{!13}
!13 = distinct !{!13, !7, !"select_divide_fusion_wrapped: argument 3"}
!14 = !{!15}
!15 = distinct !{!15, !7, !"select_divide_fusion_wrapped: argument 4"}
!16 = !{!17}
!17 = distinct !{!17, !7, !"select_divide_fusion_wrapped: argument 5"}
!18 = !{!6, !9, !11, !13, !15}
!19 = !{!9, !11, !13, !15, !17}
!20 = !{!6, !9, !13, !15, !17}
!21 = !{!6, !9, !11, !13, !17}
!22 = !{!6, !9, !11, !15, !17}
!23 = !{!6, !11, !13, !15, !17}
!24 = distinct !{!24, !25, !26}
!25 = !{!"llvm.loop.isvectorized", i32 1}
!26 = !{!"llvm.loop.unroll.runtime.disable"}
