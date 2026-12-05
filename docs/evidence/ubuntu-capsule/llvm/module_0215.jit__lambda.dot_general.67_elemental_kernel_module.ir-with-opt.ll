; ModuleID = '__compute_module_dot_general.67_elemental_kernel_module'
source_filename = "__compute_module_dot_general.67_elemental_kernel_module"
target datalayout = "e-m:e-p270:32:32-p271:32:32-p272:64:64-i64:64-i128:128-f80:128-n8:16:32:64-S128"
target triple = "x86_64-unknown-linux-gnu"

; Function Attrs: nofree norecurse nosync nounwind memory(readwrite, inaccessiblemem: none, target_mem0: none, target_mem1: none) uwtable
define noalias noundef ptr @dot_general.67_kernel(ptr readonly captures(none) %0) local_unnamed_addr #0 {
  %workgroup_id_gep = getelementptr inbounds nuw i8, ptr %0, i64 8
  %workgroup_id = load ptr, ptr %workgroup_id_gep, align 8
  %workgroup_id_y_gep = getelementptr inbounds nuw i8, ptr %workgroup_id, i64 8
  %workgroup_id_y = load i64, ptr %workgroup_id_y_gep, align 4
  %args_gep = getelementptr inbounds nuw i8, ptr %0, i64 24
  %args = load ptr, ptr %args_gep, align 8
  %arg0 = load ptr, ptr %args, align 8, !invariant.load !2, !dereferenceable !3, !align !4
  %arg1_gep = getelementptr i8, ptr %args, i64 16
  %arg1 = load ptr, ptr %arg1_gep, align 8, !invariant.load !2, !dereferenceable !5, !align !4
  %arg2_gep = getelementptr i8, ptr %args, i64 32
  %arg2 = load ptr, ptr %arg2_gep, align 8, !invariant.load !2, !dereferenceable !6, !align !4
  %2 = shl i64 %workgroup_id_y, 5
  %3 = add i64 %2, 32
  %4 = tail call i64 @llvm.smin.i64(i64 %3, i64 32)
  %.not91.i = icmp ult i64 %2, %4
  %5 = icmp eq i64 %workgroup_id_y, 0
  br i1 %5, label %.split.us, label %.split

.split.us:                                        ; preds = %1
  br i1 %.not91.i, label %dot_general.67.bdot.loop_body.us.us, label %dot_general.67.bdot.loop_body.us

dot_general.67.bdot.loop_body.us.us:              ; preds = %.split.us, %col_major_gemv_F64_4_8_35_3_1.exit.loopexit.us.us
  %dot_general.67.bdot.invar_address.06.us.us = phi i64 [ %invar.inc.us.us, %col_major_gemv_F64_4_8_35_3_1.exit.loopexit.us.us ], [ 0, %.split.us ]
  %6 = getelementptr inbounds nuw [3 x double], ptr %arg0, i64 %dot_general.67.bdot.invar_address.06.us.us
  %7 = getelementptr inbounds nuw [3 x [35 x double]], ptr %arg1, i64 %dot_general.67.bdot.invar_address.06.us.us
  %8 = getelementptr inbounds nuw [35 x double], ptr %arg2, i64 %dot_general.67.bdot.invar_address.06.us.us
  %9 = getelementptr inbounds nuw i8, ptr %7, i64 280
  %10 = getelementptr inbounds nuw i8, ptr %7, i64 560
  %11 = load double, ptr %6, align 8
  %.splatinsert62.i.us.us = insertelement <4 x double> poison, double %11, i64 0
  %.splat63.i.us.us = shufflevector <4 x double> %.splatinsert62.i.us.us, <4 x double> poison, <4 x i32> zeroinitializer
  %12 = getelementptr inbounds nuw i8, ptr %6, i64 8
  %13 = load double, ptr %12, align 8
  %.splatinsert64.i.us.us = insertelement <4 x double> poison, double %13, i64 0
  %.splat65.i.us.us = shufflevector <4 x double> %.splatinsert64.i.us.us, <4 x double> poison, <4 x i32> zeroinitializer
  %14 = getelementptr inbounds nuw i8, ptr %6, i64 16
  %15 = load double, ptr %14, align 8
  %.splatinsert66.i.us.us = insertelement <4 x double> poison, double %15, i64 0
  %.splat67.i.us.us = shufflevector <4 x double> %.splatinsert66.i.us.us, <4 x double> poison, <4 x i32> zeroinitializer
  br label %dot.inner.tiled.loop_body70.i.us.us

dot.inner.tiled.loop_body70.i.us.us:              ; preds = %dot_general.67.bdot.loop_body.us.us, %dot.inner.tiled.loop_body70.i.us.us
  %dot.inner.tiled.invar_address71.092.i.us.us = phi i64 [ %invar.inc73.i.us.us, %dot.inner.tiled.loop_body70.i.us.us ], [ %2, %dot_general.67.bdot.loop_body.us.us ]
  %invar.inc73.i.us.us = add nuw nsw i64 %dot.inner.tiled.invar_address71.092.i.us.us, 4
  %16 = getelementptr inbounds nuw double, ptr %7, i64 %dot.inner.tiled.invar_address71.092.i.us.us
  %17 = load <4 x double>, ptr %16, align 8
  %18 = getelementptr inbounds nuw double, ptr %9, i64 %dot.inner.tiled.invar_address71.092.i.us.us
  %19 = load <4 x double>, ptr %18, align 8
  %20 = getelementptr inbounds nuw double, ptr %10, i64 %dot.inner.tiled.invar_address71.092.i.us.us
  %21 = load <4 x double>, ptr %20, align 8
  %22 = fmul <4 x double> %.splat63.i.us.us, %17
  %23 = fadd <4 x double> %22, zeroinitializer
  %24 = fmul <4 x double> %.splat65.i.us.us, %19
  %25 = fadd <4 x double> %23, %24
  %26 = fmul <4 x double> %.splat67.i.us.us, %21
  %27 = fadd <4 x double> %25, %26
  %28 = getelementptr inbounds nuw double, ptr %8, i64 %dot.inner.tiled.invar_address71.092.i.us.us
  store <4 x double> %27, ptr %28, align 8
  %.not.i.us.us = icmp ult i64 %invar.inc73.i.us.us, %4
  br i1 %.not.i.us.us, label %dot.inner.tiled.loop_body70.i.us.us, label %dot.inner.epilg.outer.loop_body78.i.us.us, !llvm.loop !7

dot.inner.epilg.outer.loop_body78.i.us.us:        ; preds = %dot.inner.tiled.loop_body70.i.us.us, %dot.inner.epilg.outer.loop_header77.loopexit.i.us.us
  %dot.inner.epilg.outer.invar_address79.094.i.us.us = phi i64 [ %invar.inc81.i.us.us, %dot.inner.epilg.outer.loop_header77.loopexit.i.us.us ], [ 0, %dot.inner.tiled.loop_body70.i.us.us ]
  %invar.inc81.i.us.us = add nuw nsw i64 %dot.inner.epilg.outer.invar_address79.094.i.us.us, 1
  %29 = icmp eq i64 %dot.inner.epilg.outer.invar_address79.094.i.us.us, 0
  %30 = getelementptr inbounds nuw double, ptr %6, i64 %dot.inner.epilg.outer.invar_address79.094.i.us.us
  %31 = load double, ptr %30, align 8
  %.idx.i.us.us = mul nuw nsw i64 %dot.inner.epilg.outer.invar_address79.094.i.us.us, 280
  %32 = getelementptr inbounds nuw i8, ptr %7, i64 %.idx.i.us.us
  br i1 %29, label %dot.inner.epilg.inner.loop_body84.us.i.us.us, label %dot.inner.epilg.inner.loop_body84.i.us.us

dot.inner.epilg.inner.loop_body84.i.us.us:        ; preds = %dot.inner.epilg.outer.loop_body78.i.us.us, %dot.inner.epilg.inner.loop_body84.i.us.us
  %dot.inner.epilg.inner.invar_address85.093.i.us.us = phi i64 [ %invar.inc87.i.us.us, %dot.inner.epilg.inner.loop_body84.i.us.us ], [ 32, %dot.inner.epilg.outer.loop_body78.i.us.us ]
  %invar.inc87.i.us.us = add nuw nsw i64 %dot.inner.epilg.inner.invar_address85.093.i.us.us, 1
  %33 = getelementptr inbounds nuw double, ptr %32, i64 %dot.inner.epilg.inner.invar_address85.093.i.us.us
  %34 = load double, ptr %33, align 8
  %35 = fmul double %31, %34
  %36 = getelementptr inbounds nuw double, ptr %8, i64 %dot.inner.epilg.inner.invar_address85.093.i.us.us
  %37 = load double, ptr %36, align 8
  %38 = fadd double %35, %37
  store double %38, ptr %36, align 8
  %exitcond.i.us.us = icmp eq i64 %invar.inc87.i.us.us, 35
  br i1 %exitcond.i.us.us, label %dot.inner.epilg.outer.loop_header77.loopexit.i.us.us, label %dot.inner.epilg.inner.loop_body84.i.us.us, !llvm.loop !10

dot.inner.epilg.inner.loop_body84.us.i.us.us:     ; preds = %dot.inner.epilg.outer.loop_body78.i.us.us, %dot.inner.epilg.inner.loop_body84.us.i.us.us
  %dot.inner.epilg.inner.invar_address85.093.us.i.us.us = phi i64 [ %invar.inc87.us.i.us.us, %dot.inner.epilg.inner.loop_body84.us.i.us.us ], [ 32, %dot.inner.epilg.outer.loop_body78.i.us.us ]
  %invar.inc87.us.i.us.us = add nuw nsw i64 %dot.inner.epilg.inner.invar_address85.093.us.i.us.us, 1
  %39 = getelementptr inbounds nuw double, ptr %32, i64 %dot.inner.epilg.inner.invar_address85.093.us.i.us.us
  %40 = load double, ptr %39, align 8
  %41 = fmul double %31, %40
  %42 = getelementptr inbounds nuw double, ptr %8, i64 %dot.inner.epilg.inner.invar_address85.093.us.i.us.us
  store double %41, ptr %42, align 8
  %exitcond96.i.us.us = icmp eq i64 %invar.inc87.us.i.us.us, 35
  br i1 %exitcond96.i.us.us, label %dot.inner.epilg.outer.loop_header77.loopexit.i.us.us, label %dot.inner.epilg.inner.loop_body84.us.i.us.us, !llvm.loop !10

dot.inner.epilg.outer.loop_header77.loopexit.i.us.us: ; preds = %dot.inner.epilg.inner.loop_body84.i.us.us, %dot.inner.epilg.inner.loop_body84.us.i.us.us
  %exitcond97.i.us.us = icmp eq i64 %invar.inc81.i.us.us, 3
  br i1 %exitcond97.i.us.us, label %col_major_gemv_F64_4_8_35_3_1.exit.loopexit.us.us, label %dot.inner.epilg.outer.loop_body78.i.us.us, !llvm.loop !11

col_major_gemv_F64_4_8_35_3_1.exit.loopexit.us.us: ; preds = %dot.inner.epilg.outer.loop_header77.loopexit.i.us.us
  %invar.inc.us.us = add nuw nsw i64 %dot_general.67.bdot.invar_address.06.us.us, 1
  %exitcond29 = icmp eq i64 %invar.inc.us.us, 32
  br i1 %exitcond29, label %return, label %dot_general.67.bdot.loop_body.us.us, !llvm.loop !12

dot_general.67.bdot.loop_body.us:                 ; preds = %.split.us, %col_major_gemv_F64_4_8_35_3_1.exit.loopexit.us
  %dot_general.67.bdot.invar_address.06.us = phi i64 [ %invar.inc.us, %col_major_gemv_F64_4_8_35_3_1.exit.loopexit.us ], [ 0, %.split.us ]
  %43 = getelementptr inbounds nuw [3 x double], ptr %arg0, i64 %dot_general.67.bdot.invar_address.06.us
  %44 = getelementptr inbounds nuw [3 x [35 x double]], ptr %arg1, i64 %dot_general.67.bdot.invar_address.06.us
  %45 = getelementptr inbounds nuw [35 x double], ptr %arg2, i64 %dot_general.67.bdot.invar_address.06.us
  br label %dot.inner.epilg.outer.loop_body78.i.us

dot.inner.epilg.outer.loop_body78.i.us:           ; preds = %dot_general.67.bdot.loop_body.us, %dot.inner.epilg.outer.loop_header77.loopexit.i.us
  %dot.inner.epilg.outer.invar_address79.094.i.us = phi i64 [ %invar.inc81.i.us, %dot.inner.epilg.outer.loop_header77.loopexit.i.us ], [ 0, %dot_general.67.bdot.loop_body.us ]
  %invar.inc81.i.us = add nuw nsw i64 %dot.inner.epilg.outer.invar_address79.094.i.us, 1
  %46 = icmp eq i64 %dot.inner.epilg.outer.invar_address79.094.i.us, 0
  %47 = getelementptr inbounds nuw double, ptr %43, i64 %dot.inner.epilg.outer.invar_address79.094.i.us
  %48 = load double, ptr %47, align 8
  %.idx.i.us = mul nuw nsw i64 %dot.inner.epilg.outer.invar_address79.094.i.us, 280
  %49 = getelementptr inbounds nuw i8, ptr %44, i64 %.idx.i.us
  br i1 %46, label %dot.inner.epilg.inner.loop_body84.us.i.us, label %dot.inner.epilg.inner.loop_body84.i.us

dot.inner.epilg.inner.loop_body84.i.us:           ; preds = %dot.inner.epilg.outer.loop_body78.i.us, %dot.inner.epilg.inner.loop_body84.i.us
  %dot.inner.epilg.inner.invar_address85.093.i.us = phi i64 [ %invar.inc87.i.us, %dot.inner.epilg.inner.loop_body84.i.us ], [ 32, %dot.inner.epilg.outer.loop_body78.i.us ]
  %invar.inc87.i.us = add nuw nsw i64 %dot.inner.epilg.inner.invar_address85.093.i.us, 1
  %50 = getelementptr inbounds nuw double, ptr %49, i64 %dot.inner.epilg.inner.invar_address85.093.i.us
  %51 = load double, ptr %50, align 8
  %52 = fmul double %48, %51
  %53 = getelementptr inbounds nuw double, ptr %45, i64 %dot.inner.epilg.inner.invar_address85.093.i.us
  %54 = load double, ptr %53, align 8
  %55 = fadd double %52, %54
  store double %55, ptr %53, align 8
  %exitcond.i.us = icmp eq i64 %invar.inc87.i.us, 35
  br i1 %exitcond.i.us, label %dot.inner.epilg.outer.loop_header77.loopexit.i.us, label %dot.inner.epilg.inner.loop_body84.i.us, !llvm.loop !10

dot.inner.epilg.inner.loop_body84.us.i.us:        ; preds = %dot.inner.epilg.outer.loop_body78.i.us, %dot.inner.epilg.inner.loop_body84.us.i.us
  %dot.inner.epilg.inner.invar_address85.093.us.i.us = phi i64 [ %invar.inc87.us.i.us, %dot.inner.epilg.inner.loop_body84.us.i.us ], [ 32, %dot.inner.epilg.outer.loop_body78.i.us ]
  %invar.inc87.us.i.us = add nuw nsw i64 %dot.inner.epilg.inner.invar_address85.093.us.i.us, 1
  %56 = getelementptr inbounds nuw double, ptr %49, i64 %dot.inner.epilg.inner.invar_address85.093.us.i.us
  %57 = load double, ptr %56, align 8
  %58 = fmul double %48, %57
  %59 = getelementptr inbounds nuw double, ptr %45, i64 %dot.inner.epilg.inner.invar_address85.093.us.i.us
  store double %58, ptr %59, align 8
  %exitcond96.i.us = icmp eq i64 %invar.inc87.us.i.us, 35
  br i1 %exitcond96.i.us, label %dot.inner.epilg.outer.loop_header77.loopexit.i.us, label %dot.inner.epilg.inner.loop_body84.us.i.us, !llvm.loop !10

dot.inner.epilg.outer.loop_header77.loopexit.i.us: ; preds = %dot.inner.epilg.inner.loop_body84.i.us, %dot.inner.epilg.inner.loop_body84.us.i.us
  %exitcond97.i.us = icmp eq i64 %invar.inc81.i.us, 3
  br i1 %exitcond97.i.us, label %col_major_gemv_F64_4_8_35_3_1.exit.loopexit.us, label %dot.inner.epilg.outer.loop_body78.i.us, !llvm.loop !11

col_major_gemv_F64_4_8_35_3_1.exit.loopexit.us:   ; preds = %dot.inner.epilg.outer.loop_header77.loopexit.i.us
  %invar.inc.us = add nuw nsw i64 %dot_general.67.bdot.invar_address.06.us, 1
  %exitcond28 = icmp eq i64 %invar.inc.us, 32
  br i1 %exitcond28, label %return, label %dot_general.67.bdot.loop_body.us, !llvm.loop !12

.split:                                           ; preds = %1
  br i1 %.not91.i, label %dot_general.67.bdot.loop_body.us7, label %return

dot_general.67.bdot.loop_body.us7:                ; preds = %.split, %dot.inner.tiled.loop_exit68.i.loopexit.us22
  %dot_general.67.bdot.invar_address.06.us8 = phi i64 [ %invar.inc.us9, %dot.inner.tiled.loop_exit68.i.loopexit.us22 ], [ 0, %.split ]
  %60 = getelementptr inbounds nuw [3 x double], ptr %arg0, i64 %dot_general.67.bdot.invar_address.06.us8
  %61 = getelementptr inbounds nuw [3 x [35 x double]], ptr %arg1, i64 %dot_general.67.bdot.invar_address.06.us8
  %62 = getelementptr inbounds nuw [35 x double], ptr %arg2, i64 %dot_general.67.bdot.invar_address.06.us8
  %63 = getelementptr inbounds nuw i8, ptr %61, i64 280
  %64 = getelementptr inbounds nuw i8, ptr %61, i64 560
  %65 = load double, ptr %60, align 8
  %.splatinsert62.i.us10 = insertelement <4 x double> poison, double %65, i64 0
  %.splat63.i.us11 = shufflevector <4 x double> %.splatinsert62.i.us10, <4 x double> poison, <4 x i32> zeroinitializer
  %66 = getelementptr inbounds nuw i8, ptr %60, i64 8
  %67 = load double, ptr %66, align 8
  %.splatinsert64.i.us12 = insertelement <4 x double> poison, double %67, i64 0
  %.splat65.i.us13 = shufflevector <4 x double> %.splatinsert64.i.us12, <4 x double> poison, <4 x i32> zeroinitializer
  %68 = getelementptr inbounds nuw i8, ptr %60, i64 16
  %69 = load double, ptr %68, align 8
  %.splatinsert66.i.us14 = insertelement <4 x double> poison, double %69, i64 0
  %.splat67.i.us15 = shufflevector <4 x double> %.splatinsert66.i.us14, <4 x double> poison, <4 x i32> zeroinitializer
  br label %dot.inner.tiled.loop_body70.i.us16

dot.inner.tiled.loop_body70.i.us16:               ; preds = %dot_general.67.bdot.loop_body.us7, %dot.inner.tiled.loop_body70.i.us16
  %dot.inner.tiled.invar_address71.092.i.us17 = phi i64 [ %invar.inc73.i.us18, %dot.inner.tiled.loop_body70.i.us16 ], [ %2, %dot_general.67.bdot.loop_body.us7 ]
  %invar.inc73.i.us18 = add nuw nsw i64 %dot.inner.tiled.invar_address71.092.i.us17, 4
  %70 = getelementptr inbounds double, ptr %61, i64 %dot.inner.tiled.invar_address71.092.i.us17
  %71 = load <4 x double>, ptr %70, align 8
  %72 = getelementptr inbounds double, ptr %63, i64 %dot.inner.tiled.invar_address71.092.i.us17
  %73 = load <4 x double>, ptr %72, align 8
  %74 = getelementptr inbounds double, ptr %64, i64 %dot.inner.tiled.invar_address71.092.i.us17
  %75 = load <4 x double>, ptr %74, align 8
  %76 = fmul <4 x double> %.splat63.i.us11, %71
  %77 = fadd <4 x double> %76, zeroinitializer
  %78 = fmul <4 x double> %.splat65.i.us13, %73
  %79 = fadd <4 x double> %77, %78
  %80 = fmul <4 x double> %.splat67.i.us15, %75
  %81 = fadd <4 x double> %79, %80
  %82 = getelementptr inbounds double, ptr %62, i64 %dot.inner.tiled.invar_address71.092.i.us17
  store <4 x double> %81, ptr %82, align 8
  %.not.i.us19 = icmp ult i64 %invar.inc73.i.us18, %4
  br i1 %.not.i.us19, label %dot.inner.tiled.loop_body70.i.us16, label %dot.inner.tiled.loop_exit68.i.loopexit.us22, !llvm.loop !7

dot.inner.tiled.loop_exit68.i.loopexit.us22:      ; preds = %dot.inner.tiled.loop_body70.i.us16
  %invar.inc.us9 = add nuw nsw i64 %dot_general.67.bdot.invar_address.06.us8, 1
  %exitcond = icmp eq i64 %invar.inc.us9, 32
  br i1 %exitcond, label %return, label %dot_general.67.bdot.loop_body.us7, !llvm.loop !12

return:                                           ; preds = %dot.inner.tiled.loop_exit68.i.loopexit.us22, %col_major_gemv_F64_4_8_35_3_1.exit.loopexit.us, %col_major_gemv_F64_4_8_35_3_1.exit.loopexit.us.us, %.split
  ret ptr null
}

; Function Attrs: mustprogress nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none)
declare i64 @llvm.smin.i64(i64, i64) #1

attributes #0 = { nofree norecurse nosync nounwind memory(readwrite, inaccessiblemem: none, target_mem0: none, target_mem1: none) uwtable "frame-pointer"="all" "prefer-vector-width"="256" }
attributes #1 = { mustprogress nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none) }

!xla_cpu_memory_region_name = !{!0}
!llvm.module.flags = !{!1}

!0 = !{!"xla_cpu_emitter__dot_kernel_emitter__hlo_opcode__dot"}
!1 = !{i32 1, !"xla_dylib_index", i64 1}
!2 = !{}
!3 = !{i64 768}
!4 = !{i64 64}
!5 = !{i64 26880}
!6 = !{i64 8960}
!7 = distinct !{!7, !8, !9}
!8 = !{!"llvm.loop.unroll.disable"}
!9 = !{!"llvm.loop.vectorize.enable", i1 false}
!10 = distinct !{!10, !8, !9}
!11 = distinct !{!11, !8, !9}
!12 = distinct !{!12, !8, !9}
