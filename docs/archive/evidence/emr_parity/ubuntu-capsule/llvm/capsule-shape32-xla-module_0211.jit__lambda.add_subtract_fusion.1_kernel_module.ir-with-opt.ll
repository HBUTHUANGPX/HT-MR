; ModuleID = '__compute_module_add_subtract_fusion.1_kernel_module'
source_filename = "__compute_module_add_subtract_fusion.1_kernel_module"
target datalayout = "e-m:e-p270:32:32-p271:32:32-p272:64:64-i64:64-i128:128-f80:128-n8:16:32:64-S128"
target triple = "x86_64-unknown-linux-gnu"

; Function Attrs: nofree norecurse nosync nounwind memory(readwrite, target_mem0: none, target_mem1: none) uwtable
define noalias noundef ptr @add_subtract_fusion.1(ptr readonly captures(none) %0) local_unnamed_addr #0 {
vector.ph:
  %1 = getelementptr inbounds nuw i8, ptr %0, i64 24
  %2 = load ptr, ptr %1, align 8, !invariant.load !3
  %3 = load ptr, ptr %2, align 8, !invariant.load !3, !dereferenceable !4
  %4 = getelementptr inbounds nuw i8, ptr %2, i64 16
  %5 = load ptr, ptr %4, align 8, !invariant.load !3, !dereferenceable !5
  %6 = getelementptr inbounds nuw i8, ptr %2, i64 32
  %7 = load ptr, ptr %6, align 8, !invariant.load !3, !dereferenceable !4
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
  %19 = load ptr, ptr %18, align 8, !invariant.load !3, !dereferenceable !5
  %20 = getelementptr inbounds nuw i8, ptr %2, i64 144
  %21 = load ptr, ptr %20, align 8, !invariant.load !3, !dereferenceable !4
  %22 = getelementptr inbounds nuw i8, ptr %2, i64 160
  %23 = load ptr, ptr %22, align 8, !invariant.load !3, !dereferenceable !4
  %24 = getelementptr inbounds nuw i8, ptr %2, i64 176
  %25 = load ptr, ptr %24, align 8, !invariant.load !3, !dereferenceable !4
  tail call void @llvm.experimental.noalias.scope.decl(metadata !6)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !9)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !11)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !13)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !15)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !17)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !19)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !21)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !23)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !25)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !27)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !29)
  br label %vector.body

vector.body:                                      ; preds = %vector.body, %vector.ph
  %index = phi i64 [ 0, %vector.ph ], [ %index.next, %vector.body ]
  %26 = getelementptr inbounds nuw double, ptr %19, i64 %index
  %wide.load = load <4 x double>, ptr %26, align 8, !invariant.load !3, !alias.scope !23, !noalias !31
  %27 = fcmp ogt <4 x double> %wide.load, splat (double 0x3D719799812DEA11)
  %28 = getelementptr inbounds nuw double, ptr %9, i64 %index
  %wide.load2 = load <4 x double>, ptr %28, align 8, !invariant.load !3, !alias.scope !13, !noalias !32
  %29 = select <4 x i1> %27, <4 x double> %wide.load2, <4 x double> zeroinitializer
  %30 = tail call <4 x double> @llvm.maximum.v4f64(<4 x double> %29, <4 x double> zeroinitializer)
  %31 = tail call <4 x double> @llvm.minimum.v4f64(<4 x double> %30, <4 x double> splat (double 1.000000e+00))
  %32 = getelementptr inbounds nuw double, ptr %15, i64 %index
  %wide.load3 = load <4 x double>, ptr %32, align 8, !invariant.load !3, !alias.scope !19, !noalias !33
  %33 = getelementptr inbounds nuw double, ptr %17, i64 %index
  %wide.load4 = load <4 x double>, ptr %33, align 8, !invariant.load !3, !alias.scope !21, !noalias !34
  %34 = fmul <4 x double> %wide.load, %wide.load4
  %35 = fmul <4 x double> %wide.load3, %wide.load3
  %36 = fsub <4 x double> %34, %35
  %37 = getelementptr inbounds nuw double, ptr %13, i64 %index
  %wide.load5 = load <4 x double>, ptr %37, align 8, !invariant.load !3, !alias.scope !17, !noalias !35
  %38 = fcmp ogt <4 x double> %36, splat (double 0x3D719799812DEA11)
  %39 = tail call <4 x double> @llvm.maximum.v4f64(<4 x double> %wide.load5, <4 x double> zeroinitializer)
  %40 = tail call nsz <4 x double> @llvm.minimum.v4f64(<4 x double> %39, <4 x double> splat (double 1.000000e+00))
  %41 = getelementptr inbounds nuw double, ptr %11, i64 %index
  %wide.load6 = load <4 x double>, ptr %41, align 8, !invariant.load !3, !alias.scope !15, !noalias !36
  %42 = select <4 x i1> %38, <4 x double> %40, <4 x double> zeroinitializer
  %43 = tail call <4 x double> @llvm.maximum.v4f64(<4 x double> %wide.load6, <4 x double> zeroinitializer)
  %44 = tail call nsz <4 x double> @llvm.minimum.v4f64(<4 x double> %43, <4 x double> splat (double 1.000000e+00))
  %45 = fcmp une <4 x double> %29, %31
  %46 = getelementptr inbounds nuw double, ptr %5, i64 %index
  %wide.load7 = load <4 x double>, ptr %46, align 8, !invariant.load !3, !alias.scope !9, !noalias !37
  %47 = fcmp ogt <4 x double> %wide.load4, splat (double 0x3D719799812DEA11)
  %48 = select <4 x i1> %27, <4 x double> %42, <4 x double> %44
  %49 = tail call <4 x double> @llvm.maximum.v4f64(<4 x double> %wide.load7, <4 x double> zeroinitializer)
  %50 = tail call nsz <4 x double> @llvm.minimum.v4f64(<4 x double> %49, <4 x double> splat (double 1.000000e+00))
  %51 = select <4 x i1> %45, <4 x double> %50, <4 x double> %48
  %52 = select <4 x i1> %47, <4 x double> %51, <4 x double> zeroinitializer
  %53 = mul nuw nsw i64 %index, 3
  %54 = getelementptr inbounds nuw double, ptr %7, i64 %53
  %wide.vec = load <12 x double>, ptr %54, align 8, !invariant.load !3, !alias.scope !11, !noalias !38
  %strided.vec = shufflevector <12 x double> %wide.vec, <12 x double> poison, <4 x i32> <i32 0, i32 3, i32 6, i32 9>
  %strided.vec8 = shufflevector <12 x double> %wide.vec, <12 x double> poison, <4 x i32> <i32 1, i32 4, i32 7, i32 10>
  %strided.vec9 = shufflevector <12 x double> %wide.vec, <12 x double> poison, <4 x i32> <i32 2, i32 5, i32 8, i32 11>
  %55 = getelementptr inbounds nuw double, ptr %3, i64 %53
  %wide.vec10 = load <12 x double>, ptr %55, align 8, !invariant.load !3, !alias.scope !6, !noalias !39
  %strided.vec11 = shufflevector <12 x double> %wide.vec10, <12 x double> poison, <4 x i32> <i32 0, i32 3, i32 6, i32 9>
  %strided.vec12 = shufflevector <12 x double> %wide.vec10, <12 x double> poison, <4 x i32> <i32 1, i32 4, i32 7, i32 10>
  %strided.vec13 = shufflevector <12 x double> %wide.vec10, <12 x double> poison, <4 x i32> <i32 2, i32 5, i32 8, i32 11>
  %56 = getelementptr inbounds nuw double, ptr %23, i64 %53
  %wide.vec14 = load <12 x double>, ptr %56, align 8, !invariant.load !3, !alias.scope !27, !noalias !40
  %strided.vec15 = shufflevector <12 x double> %wide.vec14, <12 x double> poison, <4 x i32> <i32 0, i32 3, i32 6, i32 9>
  %strided.vec16 = shufflevector <12 x double> %wide.vec14, <12 x double> poison, <4 x i32> <i32 1, i32 4, i32 7, i32 10>
  %strided.vec17 = shufflevector <12 x double> %wide.vec14, <12 x double> poison, <4 x i32> <i32 2, i32 5, i32 8, i32 11>
  %57 = fmul <4 x double> %31, %strided.vec
  %58 = getelementptr inbounds nuw double, ptr %21, i64 %53
  %wide.vec18 = load <12 x double>, ptr %58, align 8, !invariant.load !3, !alias.scope !25, !noalias !41
  %strided.vec19 = shufflevector <12 x double> %wide.vec18, <12 x double> poison, <4 x i32> <i32 0, i32 3, i32 6, i32 9>
  %strided.vec20 = shufflevector <12 x double> %wide.vec18, <12 x double> poison, <4 x i32> <i32 1, i32 4, i32 7, i32 10>
  %strided.vec21 = shufflevector <12 x double> %wide.vec18, <12 x double> poison, <4 x i32> <i32 2, i32 5, i32 8, i32 11>
  %59 = fmul <4 x double> %52, %strided.vec11
  %60 = fadd <4 x double> %57, %strided.vec15
  %61 = fadd <4 x double> %59, %strided.vec19
  %62 = fsub <4 x double> %60, %61
  %63 = getelementptr inbounds nuw double, ptr %25, i64 %53
  %64 = fmul <4 x double> %31, %strided.vec8
  %65 = fmul <4 x double> %52, %strided.vec12
  %66 = fadd <4 x double> %64, %strided.vec16
  %67 = fadd <4 x double> %65, %strided.vec20
  %68 = fsub <4 x double> %66, %67
  %69 = fmul <4 x double> %31, %strided.vec9
  %70 = fmul <4 x double> %52, %strided.vec13
  %71 = fadd <4 x double> %69, %strided.vec17
  %72 = fadd <4 x double> %70, %strided.vec21
  %73 = fsub <4 x double> %71, %72
  %74 = shufflevector <4 x double> %62, <4 x double> %68, <8 x i32> <i32 0, i32 1, i32 2, i32 3, i32 4, i32 5, i32 6, i32 7>
  %75 = shufflevector <4 x double> %73, <4 x double> poison, <8 x i32> <i32 0, i32 1, i32 2, i32 3, i32 poison, i32 poison, i32 poison, i32 poison>
  %interleaved.vec = shufflevector <8 x double> %74, <8 x double> %75, <12 x i32> <i32 0, i32 4, i32 8, i32 1, i32 5, i32 9, i32 2, i32 6, i32 10, i32 3, i32 7, i32 11>
  store <12 x double> %interleaved.vec, ptr %63, align 8, !alias.scope !29, !noalias !42
  %index.next = add nuw i64 %index, 4
  %76 = icmp eq i64 %index.next, 32
  br i1 %76, label %add_subtract_fusion.1_wrapped.exit, label %vector.body, !llvm.loop !43

add_subtract_fusion.1_wrapped.exit:               ; preds = %vector.body
  ret ptr null
}

; Function Attrs: mustprogress nocallback nofree nosync nounwind willreturn memory(inaccessiblemem: readwrite)
declare void @llvm.experimental.noalias.scope.decl(metadata) #1

; Function Attrs: nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none)
declare <4 x double> @llvm.maximum.v4f64(<4 x double>, <4 x double>) #2

; Function Attrs: nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none)
declare <4 x double> @llvm.minimum.v4f64(<4 x double>, <4 x double>) #2

attributes #0 = { nofree norecurse nosync nounwind memory(readwrite, target_mem0: none, target_mem1: none) uwtable "frame-pointer"="all" "prefer-vector-width"="256" }
attributes #1 = { mustprogress nocallback nofree nosync nounwind willreturn memory(inaccessiblemem: readwrite) }
attributes #2 = { nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none) }

!llvm.module.flags = !{!0, !1}
!xla_cpu_memory_region_name = !{!2}

!0 = !{i32 2, !"Debug Info Version", i32 3}
!1 = !{i32 1, !"xla_dylib_index", i64 4}
!2 = !{!"xla_cpu_emitter__loop_fusion_kernel_emitter__hlo_opcode__fusion"}
!3 = !{}
!4 = !{i64 768}
!5 = !{i64 256}
!6 = !{!7}
!7 = distinct !{!7, !8, !"add_subtract_fusion.1_wrapped: argument 0"}
!8 = distinct !{!8, !"add_subtract_fusion.1_wrapped"}
!9 = !{!10}
!10 = distinct !{!10, !8, !"add_subtract_fusion.1_wrapped: argument 1"}
!11 = !{!12}
!12 = distinct !{!12, !8, !"add_subtract_fusion.1_wrapped: argument 2"}
!13 = !{!14}
!14 = distinct !{!14, !8, !"add_subtract_fusion.1_wrapped: argument 3"}
!15 = !{!16}
!16 = distinct !{!16, !8, !"add_subtract_fusion.1_wrapped: argument 4"}
!17 = !{!18}
!18 = distinct !{!18, !8, !"add_subtract_fusion.1_wrapped: argument 5"}
!19 = !{!20}
!20 = distinct !{!20, !8, !"add_subtract_fusion.1_wrapped: argument 6"}
!21 = !{!22}
!22 = distinct !{!22, !8, !"add_subtract_fusion.1_wrapped: argument 7"}
!23 = !{!24}
!24 = distinct !{!24, !8, !"add_subtract_fusion.1_wrapped: argument 8"}
!25 = !{!26}
!26 = distinct !{!26, !8, !"add_subtract_fusion.1_wrapped: argument 9"}
!27 = !{!28}
!28 = distinct !{!28, !8, !"add_subtract_fusion.1_wrapped: argument 10"}
!29 = !{!30}
!30 = distinct !{!30, !8, !"add_subtract_fusion.1_wrapped: argument 11"}
!31 = !{!7, !10, !12, !14, !16, !18, !20, !22, !26, !28, !30}
!32 = !{!7, !10, !12, !16, !18, !20, !22, !24, !26, !28, !30}
!33 = !{!7, !10, !12, !14, !16, !18, !22, !24, !26, !28, !30}
!34 = !{!7, !10, !12, !14, !16, !18, !20, !24, !26, !28, !30}
!35 = !{!7, !10, !12, !14, !16, !20, !22, !24, !26, !28, !30}
!36 = !{!7, !10, !12, !14, !18, !20, !22, !24, !26, !28, !30}
!37 = !{!7, !12, !14, !16, !18, !20, !22, !24, !26, !28, !30}
!38 = !{!7, !10, !14, !16, !18, !20, !22, !24, !26, !28, !30}
!39 = !{!10, !12, !14, !16, !18, !20, !22, !24, !26, !28, !30}
!40 = !{!7, !10, !12, !14, !16, !18, !20, !22, !24, !26, !30}
!41 = !{!7, !10, !12, !14, !16, !18, !20, !22, !24, !28, !30}
!42 = !{!7, !10, !12, !14, !16, !18, !20, !22, !24, !26, !28}
!43 = distinct !{!43, !44, !45, !46}
!44 = !{!"llvm.loop.unroll.disable"}
!45 = !{!"llvm.loop.isvectorized", i32 1}
!46 = !{!"llvm.loop.unroll.runtime.disable"}
