; ModuleID = '__compute_module_select_divide_fusion.2_kernel_module'
source_filename = "__compute_module_select_divide_fusion.2_kernel_module"
target datalayout = "e-m:e-p270:32:32-p271:32:32-p272:64:64-i64:64-i128:128-f80:128-n8:16:32:64-S128"
target triple = "x86_64-unknown-linux-gnu"

; Function Attrs: nofree norecurse nosync nounwind memory(readwrite, target_mem0: none, target_mem1: none) uwtable
define noalias noundef ptr @select_divide_fusion.2(ptr readonly captures(none) %0) local_unnamed_addr #0 {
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
  %index = phi i64 [ 0, %vector.ph ], [ %index.next.3, %vector.body ]
  %14 = getelementptr inbounds nuw double, ptr %11, i64 %index
  %wide.load = load <4 x double>, ptr %14, align 8, !invariant.load !3, !alias.scope !14, !noalias !18
  %15 = getelementptr inbounds nuw double, ptr %7, i64 %index
  %wide.load1 = load <4 x double>, ptr %15, align 8, !invariant.load !3, !alias.scope !10, !noalias !19
  %16 = getelementptr inbounds nuw double, ptr %9, i64 %index
  %wide.load2 = load <4 x double>, ptr %16, align 8, !invariant.load !3, !alias.scope !12, !noalias !20
  %17 = getelementptr inbounds nuw double, ptr %3, i64 %index
  %wide.load3 = load <4 x double>, ptr %17, align 8, !invariant.load !3, !alias.scope !5, !noalias !21
  %18 = getelementptr inbounds nuw double, ptr %5, i64 %index
  %wide.load4 = load <4 x double>, ptr %18, align 8, !invariant.load !3, !alias.scope !8, !noalias !22
  %19 = fmul <4 x double> %wide.load, %wide.load4
  %20 = fmul <4 x double> %wide.load1, %wide.load1
  %21 = fmul <4 x double> %wide.load1, %wide.load2
  %22 = fmul <4 x double> %wide.load3, %wide.load4
  %23 = fsub <4 x double> %19, %20
  %24 = fcmp ogt <4 x double> %23, splat (double 0x3D719799812DEA11)
  %25 = fsub <4 x double> %21, %22
  %26 = select <4 x i1> %24, <4 x double> %23, <4 x double> splat (double 1.000000e+00)
  %27 = fdiv <4 x double> %25, %26
  %28 = getelementptr inbounds nuw double, ptr %13, i64 %index
  store <4 x double> %27, ptr %28, align 8, !alias.scope !16, !noalias !23
  %index.next = or disjoint i64 %index, 4
  %29 = getelementptr inbounds nuw double, ptr %11, i64 %index.next
  %wide.load.1 = load <4 x double>, ptr %29, align 8, !invariant.load !3, !alias.scope !14, !noalias !18
  %30 = getelementptr inbounds nuw double, ptr %7, i64 %index.next
  %wide.load1.1 = load <4 x double>, ptr %30, align 8, !invariant.load !3, !alias.scope !10, !noalias !19
  %31 = getelementptr inbounds nuw double, ptr %9, i64 %index.next
  %wide.load2.1 = load <4 x double>, ptr %31, align 8, !invariant.load !3, !alias.scope !12, !noalias !20
  %32 = getelementptr inbounds nuw double, ptr %3, i64 %index.next
  %wide.load3.1 = load <4 x double>, ptr %32, align 8, !invariant.load !3, !alias.scope !5, !noalias !21
  %33 = getelementptr inbounds nuw double, ptr %5, i64 %index.next
  %wide.load4.1 = load <4 x double>, ptr %33, align 8, !invariant.load !3, !alias.scope !8, !noalias !22
  %34 = fmul <4 x double> %wide.load.1, %wide.load4.1
  %35 = fmul <4 x double> %wide.load1.1, %wide.load1.1
  %36 = fmul <4 x double> %wide.load1.1, %wide.load2.1
  %37 = fmul <4 x double> %wide.load3.1, %wide.load4.1
  %38 = fsub <4 x double> %34, %35
  %39 = fcmp ogt <4 x double> %38, splat (double 0x3D719799812DEA11)
  %40 = fsub <4 x double> %36, %37
  %41 = select <4 x i1> %39, <4 x double> %38, <4 x double> splat (double 1.000000e+00)
  %42 = fdiv <4 x double> %40, %41
  %43 = getelementptr inbounds nuw double, ptr %13, i64 %index.next
  store <4 x double> %42, ptr %43, align 8, !alias.scope !16, !noalias !23
  %index.next.1 = or disjoint i64 %index, 8
  %44 = getelementptr inbounds nuw double, ptr %11, i64 %index.next.1
  %wide.load.2 = load <4 x double>, ptr %44, align 8, !invariant.load !3, !alias.scope !14, !noalias !18
  %45 = getelementptr inbounds nuw double, ptr %7, i64 %index.next.1
  %wide.load1.2 = load <4 x double>, ptr %45, align 8, !invariant.load !3, !alias.scope !10, !noalias !19
  %46 = getelementptr inbounds nuw double, ptr %9, i64 %index.next.1
  %wide.load2.2 = load <4 x double>, ptr %46, align 8, !invariant.load !3, !alias.scope !12, !noalias !20
  %47 = getelementptr inbounds nuw double, ptr %3, i64 %index.next.1
  %wide.load3.2 = load <4 x double>, ptr %47, align 8, !invariant.load !3, !alias.scope !5, !noalias !21
  %48 = getelementptr inbounds nuw double, ptr %5, i64 %index.next.1
  %wide.load4.2 = load <4 x double>, ptr %48, align 8, !invariant.load !3, !alias.scope !8, !noalias !22
  %49 = fmul <4 x double> %wide.load.2, %wide.load4.2
  %50 = fmul <4 x double> %wide.load1.2, %wide.load1.2
  %51 = fmul <4 x double> %wide.load1.2, %wide.load2.2
  %52 = fmul <4 x double> %wide.load3.2, %wide.load4.2
  %53 = fsub <4 x double> %49, %50
  %54 = fcmp ogt <4 x double> %53, splat (double 0x3D719799812DEA11)
  %55 = fsub <4 x double> %51, %52
  %56 = select <4 x i1> %54, <4 x double> %53, <4 x double> splat (double 1.000000e+00)
  %57 = fdiv <4 x double> %55, %56
  %58 = getelementptr inbounds nuw double, ptr %13, i64 %index.next.1
  store <4 x double> %57, ptr %58, align 8, !alias.scope !16, !noalias !23
  %index.next.2 = or disjoint i64 %index, 12
  %59 = getelementptr inbounds nuw double, ptr %11, i64 %index.next.2
  %wide.load.3 = load <4 x double>, ptr %59, align 8, !invariant.load !3, !alias.scope !14, !noalias !18
  %60 = getelementptr inbounds nuw double, ptr %7, i64 %index.next.2
  %wide.load1.3 = load <4 x double>, ptr %60, align 8, !invariant.load !3, !alias.scope !10, !noalias !19
  %61 = getelementptr inbounds nuw double, ptr %9, i64 %index.next.2
  %wide.load2.3 = load <4 x double>, ptr %61, align 8, !invariant.load !3, !alias.scope !12, !noalias !20
  %62 = getelementptr inbounds nuw double, ptr %3, i64 %index.next.2
  %wide.load3.3 = load <4 x double>, ptr %62, align 8, !invariant.load !3, !alias.scope !5, !noalias !21
  %63 = getelementptr inbounds nuw double, ptr %5, i64 %index.next.2
  %wide.load4.3 = load <4 x double>, ptr %63, align 8, !invariant.load !3, !alias.scope !8, !noalias !22
  %64 = fmul <4 x double> %wide.load.3, %wide.load4.3
  %65 = fmul <4 x double> %wide.load1.3, %wide.load1.3
  %66 = fmul <4 x double> %wide.load1.3, %wide.load2.3
  %67 = fmul <4 x double> %wide.load3.3, %wide.load4.3
  %68 = fsub <4 x double> %64, %65
  %69 = fcmp ogt <4 x double> %68, splat (double 0x3D719799812DEA11)
  %70 = fsub <4 x double> %66, %67
  %71 = select <4 x i1> %69, <4 x double> %68, <4 x double> splat (double 1.000000e+00)
  %72 = fdiv <4 x double> %70, %71
  %73 = getelementptr inbounds nuw double, ptr %13, i64 %index.next.2
  store <4 x double> %72, ptr %73, align 8, !alias.scope !16, !noalias !23
  %index.next.3 = add nuw nsw i64 %index, 16
  %74 = icmp eq i64 %index.next.3, 544
  br i1 %74, label %scalar.ph, label %vector.body, !llvm.loop !24

scalar.ph:                                        ; preds = %vector.body
  %75 = getelementptr inbounds nuw i8, ptr %11, i64 4352
  %76 = load double, ptr %75, align 8, !invariant.load !3, !alias.scope !14, !noalias !18
  %77 = getelementptr inbounds nuw i8, ptr %7, i64 4352
  %78 = load double, ptr %77, align 8, !invariant.load !3, !alias.scope !10, !noalias !19
  %79 = getelementptr inbounds nuw i8, ptr %9, i64 4352
  %80 = load double, ptr %79, align 8, !invariant.load !3, !alias.scope !12, !noalias !20
  %81 = getelementptr inbounds nuw i8, ptr %3, i64 4352
  %82 = load double, ptr %81, align 8, !invariant.load !3, !alias.scope !5, !noalias !21
  %83 = getelementptr inbounds nuw i8, ptr %5, i64 4352
  %84 = load double, ptr %83, align 8, !invariant.load !3, !alias.scope !8, !noalias !22
  %85 = fmul double %76, %84
  %86 = fmul double %78, %78
  %87 = fmul double %78, %80
  %88 = fmul double %82, %84
  %89 = fsub double %85, %86
  %90 = fcmp ogt double %89, 0x3D719799812DEA11
  %91 = fsub double %87, %88
  %92 = select i1 %90, double %89, double 1.000000e+00
  %93 = fdiv double %91, %92
  %94 = getelementptr inbounds nuw i8, ptr %13, i64 4352
  store double %93, ptr %94, align 8, !alias.scope !16, !noalias !23
  ret ptr null
}

; Function Attrs: mustprogress nocallback nofree nosync nounwind willreturn memory(inaccessiblemem: readwrite)
declare void @llvm.experimental.noalias.scope.decl(metadata) #1

attributes #0 = { nofree norecurse nosync nounwind memory(readwrite, target_mem0: none, target_mem1: none) uwtable "frame-pointer"="all" "prefer-vector-width"="256" }
attributes #1 = { mustprogress nocallback nofree nosync nounwind willreturn memory(inaccessiblemem: readwrite) }

!llvm.module.flags = !{!0, !1}
!xla_cpu_memory_region_name = !{!2}

!0 = !{i32 2, !"Debug Info Version", i32 3}
!1 = !{i32 1, !"xla_dylib_index", i64 13}
!2 = !{!"xla_cpu_emitter__loop_fusion_kernel_emitter__hlo_opcode__fusion"}
!3 = !{}
!4 = !{i64 4360}
!5 = !{!6}
!6 = distinct !{!6, !7, !"select_divide_fusion.2_wrapped: argument 0"}
!7 = distinct !{!7, !"select_divide_fusion.2_wrapped"}
!8 = !{!9}
!9 = distinct !{!9, !7, !"select_divide_fusion.2_wrapped: argument 1"}
!10 = !{!11}
!11 = distinct !{!11, !7, !"select_divide_fusion.2_wrapped: argument 2"}
!12 = !{!13}
!13 = distinct !{!13, !7, !"select_divide_fusion.2_wrapped: argument 3"}
!14 = !{!15}
!15 = distinct !{!15, !7, !"select_divide_fusion.2_wrapped: argument 4"}
!16 = !{!17}
!17 = distinct !{!17, !7, !"select_divide_fusion.2_wrapped: argument 5"}
!18 = !{!6, !9, !11, !13, !17}
!19 = !{!6, !9, !13, !15, !17}
!20 = !{!6, !9, !11, !15, !17}
!21 = !{!9, !11, !13, !15, !17}
!22 = !{!6, !11, !13, !15, !17}
!23 = !{!6, !9, !11, !13, !15}
!24 = distinct !{!24, !25, !26}
!25 = !{!"llvm.loop.isvectorized", i32 1}
!26 = !{!"llvm.loop.unroll.runtime.disable"}
