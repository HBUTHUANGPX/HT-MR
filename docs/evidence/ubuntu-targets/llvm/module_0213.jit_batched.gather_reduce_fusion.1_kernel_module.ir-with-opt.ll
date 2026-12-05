; ModuleID = '__compute_module_gather_reduce_fusion.1_kernel_module'
source_filename = "__compute_module_gather_reduce_fusion.1_kernel_module"
target datalayout = "e-m:e-p270:32:32-p271:32:32-p272:64:64-i64:64-i128:128-f80:128-n8:16:32:64-S128"
target triple = "x86_64-unknown-linux-gnu"

; Function Attrs: nofree norecurse nosync nounwind memory(readwrite, target_mem0: none, target_mem1: none) uwtable
define noalias noundef ptr @gather_reduce_fusion.1(ptr readonly captures(none) %0) local_unnamed_addr #0 {
vector.ph:
  %1 = getelementptr inbounds nuw i8, ptr %0, i64 24
  %2 = load ptr, ptr %1, align 8, !invariant.load !3
  %3 = load ptr, ptr %2, align 8, !invariant.load !3, !dereferenceable !4
  %4 = getelementptr inbounds nuw i8, ptr %2, i64 16
  %5 = load ptr, ptr %4, align 8, !invariant.load !3, !dereferenceable !5
  %6 = getelementptr inbounds nuw i8, ptr %2, i64 32
  %7 = load ptr, ptr %6, align 8, !invariant.load !3, !dereferenceable !6
  tail call void @llvm.experimental.noalias.scope.decl(metadata !7)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !10)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !12)
  %.pre = load i32, ptr %3, align 4, !invariant.load !3, !alias.scope !7, !noalias !14
  %.phi.trans.insert = getelementptr inbounds nuw i8, ptr %3, i64 4
  %.pre1 = load i32, ptr %.phi.trans.insert, align 4, !invariant.load !3, !alias.scope !7, !noalias !14
  %.phi.trans.insert2 = getelementptr inbounds nuw i8, ptr %3, i64 8
  %.pre3 = load i32, ptr %.phi.trans.insert2, align 4, !invariant.load !3, !alias.scope !7, !noalias !14
  %.phi.trans.insert5 = getelementptr inbounds nuw i8, ptr %3, i64 12
  %.pre6 = load i32, ptr %.phi.trans.insert5, align 4, !invariant.load !3, !alias.scope !7, !noalias !14
  %8 = tail call i32 @llvm.smax.i32(i32 %.pre, i32 0)
  %9 = tail call i32 @llvm.umin.i32(i32 %8, i32 13)
  %10 = tail call i32 @llvm.smax.i32(i32 %.pre1, i32 0)
  %11 = tail call i32 @llvm.umin.i32(i32 %10, i32 4)
  %12 = zext nneg i32 %11 to i64
  %narrow = mul nuw nsw i32 %9, 7
  %13 = zext nneg i32 %narrow to i64
  %14 = tail call i32 @llvm.smax.i32(i32 %.pre3, i32 0)
  %15 = tail call i32 @llvm.umin.i32(i32 %14, i32 13)
  %16 = tail call i32 @llvm.smax.i32(i32 %.pre6, i32 0)
  %17 = tail call i32 @llvm.umin.i32(i32 %16, i32 4)
  %18 = zext nneg i32 %17 to i64
  %narrow.1 = mul nuw nsw i32 %15, 7
  %19 = zext nneg i32 %narrow.1 to i64
  %20 = getelementptr double, ptr %5, i64 %12
  %21 = getelementptr double, ptr %20, i64 %13
  %wide.masked.load = tail call <4 x double> @llvm.masked.load.v4f64.p0(ptr align 8 %21, <4 x i1> <i1 true, i1 true, i1 true, i1 false>, <4 x double> poison), !invariant.load !3, !alias.scope !10, !noalias !15
  %22 = fadd reassoc <4 x double> %wide.masked.load, <double 0.000000e+00, double 0.000000e+00, double 0.000000e+00, double poison>
  %23 = getelementptr double, ptr %5, i64 %18
  %24 = getelementptr double, ptr %23, i64 %19
  %wide.masked.load7 = tail call <4 x double> @llvm.masked.load.v4f64.p0(ptr align 8 %24, <4 x i1> <i1 true, i1 true, i1 true, i1 false>, <4 x double> poison), !invariant.load !3, !alias.scope !10, !noalias !15
  %25 = fadd reassoc <4 x double> %22, %wide.masked.load7
  tail call void @llvm.masked.store.v4f64.p0(<4 x double> %25, ptr align 8 %7, <4 x i1> <i1 true, i1 true, i1 true, i1 false>), !alias.scope !12, !noalias !16
  ret ptr null
}

; Function Attrs: mustprogress nocallback nofree nosync nounwind willreturn memory(inaccessiblemem: readwrite)
declare void @llvm.experimental.noalias.scope.decl(metadata) #1

; Function Attrs: mustprogress nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none)
declare i32 @llvm.smax.i32(i32, i32) #2

; Function Attrs: nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none)
declare i32 @llvm.umin.i32(i32, i32) #3

; Function Attrs: nocallback nofree nosync nounwind willreturn memory(argmem: read)
declare <4 x double> @llvm.masked.load.v4f64.p0(ptr captures(none), <4 x i1>, <4 x double>) #4

; Function Attrs: nocallback nofree nosync nounwind willreturn memory(argmem: write)
declare void @llvm.masked.store.v4f64.p0(<4 x double>, ptr captures(none), <4 x i1>) #5

attributes #0 = { nofree norecurse nosync nounwind memory(readwrite, target_mem0: none, target_mem1: none) uwtable "frame-pointer"="all" "prefer-vector-width"="256" }
attributes #1 = { mustprogress nocallback nofree nosync nounwind willreturn memory(inaccessiblemem: readwrite) }
attributes #2 = { mustprogress nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none) }
attributes #3 = { nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none) }
attributes #4 = { nocallback nofree nosync nounwind willreturn memory(argmem: read) }
attributes #5 = { nocallback nofree nosync nounwind willreturn memory(argmem: write) }

!llvm.module.flags = !{!0, !1}
!xla_cpu_memory_region_name = !{!2}

!0 = !{i32 2, !"Debug Info Version", i32 3}
!1 = !{i32 1, !"xla_dylib_index", i64 11}
!2 = !{!"xla_cpu_emitter__loop_fusion_kernel_emitter__hlo_opcode__fusion"}
!3 = !{}
!4 = !{i64 16}
!5 = !{i64 3110912}
!6 = !{i64 24}
!7 = !{!8}
!8 = distinct !{!8, !9, !"gather_reduce_fusion.1_wrapped: argument 0"}
!9 = distinct !{!9, !"gather_reduce_fusion.1_wrapped"}
!10 = !{!11}
!11 = distinct !{!11, !9, !"gather_reduce_fusion.1_wrapped: argument 1"}
!12 = !{!13}
!13 = distinct !{!13, !9, !"gather_reduce_fusion.1_wrapped: argument 2"}
!14 = !{!11, !13}
!15 = !{!8, !13}
!16 = !{!8, !11}
