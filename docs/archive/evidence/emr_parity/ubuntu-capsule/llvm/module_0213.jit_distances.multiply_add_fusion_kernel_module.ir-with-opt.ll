; ModuleID = '__compute_module_multiply_add_fusion_kernel_module'
source_filename = "__compute_module_multiply_add_fusion_kernel_module"
target datalayout = "e-m:e-p270:32:32-p271:32:32-p272:64:64-i64:64-i128:128-f80:128-n8:16:32:64-S128"
target triple = "x86_64-unknown-linux-gnu"

; Function Attrs: nofree norecurse nosync nounwind memory(readwrite, target_mem0: none, target_mem1: none) uwtable
define noalias noundef ptr @multiply_add_fusion(ptr readonly captures(none) %0) local_unnamed_addr #0 {
vector.ph:
  %1 = getelementptr inbounds nuw i8, ptr %0, i64 24
  %2 = load ptr, ptr %1, align 8, !invariant.load !3
  %3 = load ptr, ptr %2, align 8, !invariant.load !3, !dereferenceable !4
  %4 = getelementptr inbounds nuw i8, ptr %2, i64 16
  %5 = load ptr, ptr %4, align 8, !invariant.load !3, !dereferenceable !5
  %6 = getelementptr inbounds nuw i8, ptr %2, i64 32
  %7 = load ptr, ptr %6, align 8, !invariant.load !3, !dereferenceable !5
  %8 = getelementptr inbounds nuw i8, ptr %2, i64 48
  %9 = load ptr, ptr %8, align 8, !invariant.load !3, !dereferenceable !5
  %10 = getelementptr inbounds nuw i8, ptr %2, i64 64
  %11 = load ptr, ptr %10, align 8, !invariant.load !3, !dereferenceable !5
  %12 = getelementptr inbounds nuw i8, ptr %2, i64 80
  %13 = load ptr, ptr %12, align 8, !invariant.load !3, !dereferenceable !5
  %14 = getelementptr inbounds nuw i8, ptr %2, i64 96
  %15 = load ptr, ptr %14, align 8, !invariant.load !3, !dereferenceable !5
  %16 = getelementptr inbounds nuw i8, ptr %2, i64 112
  %17 = load ptr, ptr %16, align 8, !invariant.load !3, !dereferenceable !5
  %18 = getelementptr inbounds nuw i8, ptr %2, i64 128
  %19 = load ptr, ptr %18, align 8, !invariant.load !3, !dereferenceable !4
  tail call void @llvm.experimental.noalias.scope.decl(metadata !6)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !9)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !11)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !13)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !15)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !17)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !19)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !21)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !23)
  br label %vector.body

vector.body:                                      ; preds = %vector.body, %vector.ph
  %index = phi i64 [ 0, %vector.ph ], [ %index.next, %vector.body ]
  %20 = getelementptr inbounds nuw double, ptr %13, i64 %index
  %wide.load = load <4 x double>, ptr %20, align 8, !invariant.load !3, !alias.scope !17, !noalias !25
  %21 = getelementptr inbounds nuw double, ptr %15, i64 %index
  %wide.load2 = load <4 x double>, ptr %21, align 8, !invariant.load !3, !alias.scope !19, !noalias !26
  %22 = getelementptr inbounds nuw double, ptr %17, i64 %index
  %wide.load3 = load <4 x double>, ptr %22, align 8, !invariant.load !3, !alias.scope !21, !noalias !27
  %23 = fmul <4 x double> %wide.load2, %wide.load3
  %24 = fmul <4 x double> %wide.load, %wide.load
  %25 = fsub <4 x double> %23, %24
  %26 = getelementptr inbounds nuw double, ptr %11, i64 %index
  %wide.load4 = load <4 x double>, ptr %26, align 8, !invariant.load !3, !alias.scope !15, !noalias !28
  %27 = getelementptr inbounds nuw double, ptr %7, i64 %index
  %wide.load5 = load <4 x double>, ptr %27, align 8, !invariant.load !3, !alias.scope !11, !noalias !29
  %28 = fcmp ogt <4 x double> %25, splat (double 0x3D719799812DEA11)
  %29 = tail call <4 x double> @llvm.maximum.v4f64(<4 x double> %wide.load4, <4 x double> zeroinitializer)
  %30 = tail call nsz <4 x double> @llvm.minimum.v4f64(<4 x double> %29, <4 x double> splat (double 1.000000e+00))
  %31 = getelementptr inbounds nuw double, ptr %9, i64 %index
  %wide.load6 = load <4 x double>, ptr %31, align 8, !invariant.load !3, !alias.scope !13, !noalias !30
  %32 = fcmp ogt <4 x double> %wide.load3, splat (double 0x3D719799812DEA11)
  %33 = select <4 x i1> %32, <4 x double> %wide.load5, <4 x double> zeroinitializer
  %34 = tail call <4 x double> @llvm.maximum.v4f64(<4 x double> %33, <4 x double> zeroinitializer)
  %35 = tail call <4 x double> @llvm.minimum.v4f64(<4 x double> %34, <4 x double> splat (double 1.000000e+00))
  %36 = select <4 x i1> %28, <4 x double> %30, <4 x double> zeroinitializer
  %37 = tail call <4 x double> @llvm.maximum.v4f64(<4 x double> %wide.load6, <4 x double> zeroinitializer)
  %38 = tail call nsz <4 x double> @llvm.minimum.v4f64(<4 x double> %37, <4 x double> splat (double 1.000000e+00))
  %39 = fcmp une <4 x double> %33, %35
  %40 = getelementptr inbounds nuw double, ptr %5, i64 %index
  %wide.load7 = load <4 x double>, ptr %40, align 8, !invariant.load !3, !alias.scope !9, !noalias !31
  %41 = fcmp ogt <4 x double> %wide.load2, splat (double 0x3D719799812DEA11)
  %42 = select <4 x i1> %32, <4 x double> %36, <4 x double> %38
  %43 = tail call <4 x double> @llvm.maximum.v4f64(<4 x double> %wide.load7, <4 x double> zeroinitializer)
  %44 = tail call nsz <4 x double> @llvm.minimum.v4f64(<4 x double> %43, <4 x double> splat (double 1.000000e+00))
  %45 = select <4 x i1> %39, <4 x double> %44, <4 x double> %42
  %46 = select <4 x i1> %41, <4 x double> %45, <4 x double> zeroinitializer
  %47 = mul nuw nsw i64 %index, 3
  %48 = getelementptr inbounds nuw double, ptr %3, i64 %47
  %wide.vec = load <12 x double>, ptr %48, align 8, !alias.scope !6, !noalias !32
  %strided.vec = shufflevector <12 x double> %wide.vec, <12 x double> poison, <4 x i32> <i32 0, i32 3, i32 6, i32 9>
  %strided.vec8 = shufflevector <12 x double> %wide.vec, <12 x double> poison, <4 x i32> <i32 1, i32 4, i32 7, i32 10>
  %strided.vec9 = shufflevector <12 x double> %wide.vec, <12 x double> poison, <4 x i32> <i32 2, i32 5, i32 8, i32 11>
  %49 = getelementptr inbounds nuw double, ptr %19, i64 %47
  %wide.vec10 = load <12 x double>, ptr %49, align 8, !invariant.load !3, !alias.scope !23, !noalias !33
  %strided.vec11 = shufflevector <12 x double> %wide.vec10, <12 x double> poison, <4 x i32> <i32 0, i32 3, i32 6, i32 9>
  %strided.vec12 = shufflevector <12 x double> %wide.vec10, <12 x double> poison, <4 x i32> <i32 1, i32 4, i32 7, i32 10>
  %50 = fmul <4 x double> %46, %strided.vec
  %51 = fadd <4 x double> %strided.vec11, %50
  %52 = fmul <4 x double> %46, %strided.vec8
  %53 = fadd <4 x double> %strided.vec12, %52
  %54 = fmul <4 x double> %46, %strided.vec9
  %55 = shufflevector <4 x double> %51, <4 x double> %53, <8 x i32> <i32 0, i32 1, i32 2, i32 3, i32 4, i32 5, i32 6, i32 7>
  %56 = shufflevector <12 x double> %wide.vec10, <12 x double> poison, <8 x i32> <i32 2, i32 5, i32 8, i32 11, i32 poison, i32 poison, i32 poison, i32 poison>
  %57 = shufflevector <4 x double> %54, <4 x double> poison, <8 x i32> <i32 0, i32 1, i32 2, i32 3, i32 poison, i32 poison, i32 poison, i32 poison>
  %58 = fadd <8 x double> %56, %57
  %interleaved.vec = shufflevector <8 x double> %55, <8 x double> %58, <12 x i32> <i32 0, i32 4, i32 8, i32 1, i32 5, i32 9, i32 2, i32 6, i32 10, i32 3, i32 7, i32 11>
  store <12 x double> %interleaved.vec, ptr %48, align 8, !alias.scope !6, !noalias !32
  %index.next = add nuw i64 %index, 4
  %59 = icmp eq i64 %index.next, 544
  br i1 %59, label %scalar.ph, label %vector.body, !llvm.loop !34

scalar.ph:                                        ; preds = %vector.body, %scalar.ph
  %60 = phi i64 [ %116, %scalar.ph ], [ 544, %vector.body ]
  %61 = getelementptr inbounds nuw double, ptr %13, i64 %60
  %62 = load double, ptr %61, align 8, !invariant.load !3, !alias.scope !17, !noalias !25
  %63 = getelementptr inbounds nuw double, ptr %15, i64 %60
  %64 = load double, ptr %63, align 8, !invariant.load !3, !alias.scope !19, !noalias !26
  %65 = getelementptr inbounds nuw double, ptr %17, i64 %60
  %66 = load double, ptr %65, align 8, !invariant.load !3, !alias.scope !21, !noalias !27
  %67 = fmul double %64, %66
  %68 = fmul double %62, %62
  %69 = fsub double %67, %68
  %70 = getelementptr inbounds nuw double, ptr %11, i64 %60
  %71 = load double, ptr %70, align 8, !invariant.load !3, !alias.scope !15, !noalias !28
  %72 = getelementptr inbounds nuw double, ptr %7, i64 %60
  %73 = load double, ptr %72, align 8, !invariant.load !3, !alias.scope !11, !noalias !29
  %74 = fcmp ogt double %69, 0x3D719799812DEA11
  %75 = tail call double @llvm.maximum.f64(double %71, double 0.000000e+00)
  %76 = tail call nsz double @llvm.minimum.f64(double %75, double 1.000000e+00)
  %77 = getelementptr inbounds nuw double, ptr %9, i64 %60
  %78 = load double, ptr %77, align 8, !invariant.load !3, !alias.scope !13, !noalias !30
  %79 = fcmp ogt double %66, 0x3D719799812DEA11
  %80 = select i1 %79, double %73, double 0.000000e+00
  %81 = tail call double @llvm.maximum.f64(double %80, double 0.000000e+00)
  %82 = tail call double @llvm.minimum.f64(double %81, double 1.000000e+00)
  %83 = select i1 %74, double %76, double 0.000000e+00
  %84 = tail call double @llvm.maximum.f64(double %78, double 0.000000e+00)
  %85 = tail call nsz double @llvm.minimum.f64(double %84, double 1.000000e+00)
  %86 = fcmp une double %80, %82
  %87 = getelementptr inbounds nuw double, ptr %5, i64 %60
  %88 = load double, ptr %87, align 8, !invariant.load !3, !alias.scope !9, !noalias !31
  %89 = fcmp ogt double %64, 0x3D719799812DEA11
  %90 = select i1 %79, double %83, double %85
  %91 = tail call double @llvm.maximum.f64(double %88, double 0.000000e+00)
  %92 = tail call nsz double @llvm.minimum.f64(double %91, double 1.000000e+00)
  %93 = select i1 %86, double %92, double %90
  %94 = select i1 %89, double %93, double 0.000000e+00
  %95 = mul nuw nsw i64 %60, 3
  %96 = getelementptr inbounds nuw double, ptr %3, i64 %95
  %97 = load double, ptr %96, align 8, !alias.scope !6, !noalias !32
  %98 = getelementptr inbounds nuw double, ptr %19, i64 %95
  %99 = load double, ptr %98, align 8, !invariant.load !3, !alias.scope !23, !noalias !33
  %100 = fmul double %94, %97
  %101 = fadd double %99, %100
  store double %101, ptr %96, align 8, !alias.scope !6, !noalias !32
  %102 = add nuw nsw i64 %95, 1
  %103 = getelementptr inbounds nuw double, ptr %3, i64 %102
  %104 = load double, ptr %103, align 8, !alias.scope !6, !noalias !32
  %105 = getelementptr inbounds nuw double, ptr %19, i64 %102
  %106 = load double, ptr %105, align 8, !invariant.load !3, !alias.scope !23, !noalias !33
  %107 = fmul double %94, %104
  %108 = fadd double %106, %107
  store double %108, ptr %103, align 8, !alias.scope !6, !noalias !32
  %109 = add nuw nsw i64 %95, 2
  %110 = getelementptr inbounds nuw double, ptr %3, i64 %109
  %111 = load double, ptr %110, align 8, !alias.scope !6, !noalias !32
  %112 = getelementptr inbounds nuw double, ptr %19, i64 %109
  %113 = load double, ptr %112, align 8, !invariant.load !3, !alias.scope !23, !noalias !33
  %114 = fmul double %94, %111
  %115 = fadd double %113, %114
  store double %115, ptr %110, align 8, !alias.scope !6, !noalias !32
  %116 = add nuw nsw i64 %60, 1
  %exitcond.not = icmp eq i64 %116, 545
  br i1 %exitcond.not, label %multiply_add_fusion_wrapped.exit, label %scalar.ph, !llvm.loop !38

multiply_add_fusion_wrapped.exit:                 ; preds = %scalar.ph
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
!1 = !{i32 1, !"xla_dylib_index", i64 6}
!2 = !{!"xla_cpu_emitter__loop_fusion_kernel_emitter__hlo_opcode__fusion"}
!3 = !{}
!4 = !{i64 13080}
!5 = !{i64 4360}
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
!34 = distinct !{!34, !35, !36, !37}
!35 = !{!"llvm.loop.unroll.disable"}
!36 = !{!"llvm.loop.isvectorized", i32 1}
!37 = !{!"llvm.loop.unroll.runtime.disable"}
!38 = distinct !{!38, !35, !36}
