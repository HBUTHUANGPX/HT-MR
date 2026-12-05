; ModuleID = '__compute_module_dot.5348_elemental_kernel_module'
source_filename = "__compute_module_dot.5348_elemental_kernel_module"
target datalayout = "e-m:e-p270:32:32-p271:32:32-p272:64:64-i64:64-i128:128-f80:128-n8:16:32:64-S128"
target triple = "x86_64-unknown-linux-gnu"

; Function Attrs: nofree norecurse nosync nounwind memory(readwrite, inaccessiblemem: none, target_mem0: none, target_mem1: none) uwtable
define noalias noundef ptr @dot.5348_kernel(ptr readonly captures(none) %0) local_unnamed_addr #0 {
  %args_gep = getelementptr inbounds nuw i8, ptr %0, i64 24
  %args = load ptr, ptr %args_gep, align 8
  %arg0 = load ptr, ptr %args, align 8, !invariant.load !2, !dereferenceable !3, !align !4
  %arg1_gep = getelementptr i8, ptr %args, i64 16
  %arg1 = load ptr, ptr %arg1_gep, align 8, !invariant.load !2, !dereferenceable !3, !align !4
  %arg2_gep = getelementptr i8, ptr %args, i64 32
  %arg2 = load ptr, ptr %arg2_gep, align 8, !invariant.load !2, !dereferenceable !3, !align !4
  br label %dot.5348.bdot.loop_body

dot.5348.bdot.loop_body:                          ; preds = %1, %dot.5348.bdot.loop_body
  %dot.5348.bdot.invar_address.015 = phi i64 [ 0, %1 ], [ %invar.inc, %dot.5348.bdot.loop_body ]
  %2 = getelementptr inbounds nuw [3 x [3 x double]], ptr %arg0, i64 %dot.5348.bdot.invar_address.015
  %3 = getelementptr inbounds nuw [3 x [3 x double]], ptr %arg1, i64 %dot.5348.bdot.invar_address.015
  %4 = getelementptr inbounds nuw [3 x [3 x double]], ptr %arg2, i64 %dot.5348.bdot.invar_address.015
  %5 = load double, ptr %2, align 8
  %6 = load double, ptr %3, align 8
  %7 = fmul double %5, %6
  %8 = fadd double %7, 0.000000e+00
  %9 = getelementptr inbounds nuw i8, ptr %2, i64 8
  %10 = load double, ptr %9, align 8
  %gep.1 = getelementptr inbounds nuw i8, ptr %3, i64 24
  %11 = load double, ptr %gep.1, align 8
  %12 = fmul double %10, %11
  %13 = fadd double %8, %12
  %14 = getelementptr inbounds nuw i8, ptr %2, i64 16
  %15 = load double, ptr %14, align 8
  %gep.2 = getelementptr inbounds nuw i8, ptr %3, i64 48
  %16 = load double, ptr %gep.2, align 8
  %17 = fmul double %15, %16
  %18 = fadd double %13, %17
  store double %18, ptr %4, align 8
  %invariant.gep.1 = getelementptr inbounds nuw i8, ptr %3, i64 8
  %19 = load double, ptr %2, align 8
  %20 = load double, ptr %invariant.gep.1, align 8
  %21 = fmul double %19, %20
  %22 = fadd double %21, 0.000000e+00
  %23 = load double, ptr %9, align 8
  %gep.1.1 = getelementptr inbounds nuw i8, ptr %3, i64 32
  %24 = load double, ptr %gep.1.1, align 8
  %25 = fmul double %23, %24
  %26 = fadd double %22, %25
  %27 = load double, ptr %14, align 8
  %gep.2.1 = getelementptr inbounds nuw i8, ptr %3, i64 56
  %28 = load double, ptr %gep.2.1, align 8
  %29 = fmul double %27, %28
  %30 = fadd double %26, %29
  %31 = getelementptr inbounds nuw i8, ptr %4, i64 8
  store double %30, ptr %31, align 8
  %invariant.gep.2 = getelementptr inbounds nuw i8, ptr %3, i64 16
  %32 = load double, ptr %2, align 8
  %33 = load double, ptr %invariant.gep.2, align 8
  %34 = fmul double %32, %33
  %35 = fadd double %34, 0.000000e+00
  %36 = load double, ptr %9, align 8
  %gep.1.2 = getelementptr inbounds nuw i8, ptr %3, i64 40
  %37 = load double, ptr %gep.1.2, align 8
  %38 = fmul double %36, %37
  %39 = fadd double %35, %38
  %40 = load double, ptr %14, align 8
  %gep.2.2 = getelementptr inbounds nuw i8, ptr %3, i64 64
  %41 = load double, ptr %gep.2.2, align 8
  %42 = fmul double %40, %41
  %43 = fadd double %39, %42
  %44 = getelementptr inbounds nuw i8, ptr %4, i64 16
  store double %43, ptr %44, align 8
  %.split.1 = getelementptr inbounds nuw i8, ptr %2, i64 24
  %.split10.1 = getelementptr inbounds nuw i8, ptr %4, i64 24
  %45 = load double, ptr %.split.1, align 8
  %46 = load double, ptr %3, align 8
  %47 = fmul double %45, %46
  %48 = fadd double %47, 0.000000e+00
  %49 = getelementptr inbounds nuw i8, ptr %2, i64 32
  %50 = load double, ptr %49, align 8
  %51 = load double, ptr %gep.1, align 8
  %52 = fmul double %50, %51
  %53 = fadd double %48, %52
  %54 = getelementptr inbounds nuw i8, ptr %2, i64 40
  %55 = load double, ptr %54, align 8
  %56 = load double, ptr %gep.2, align 8
  %57 = fmul double %55, %56
  %58 = fadd double %53, %57
  store double %58, ptr %.split10.1, align 8
  %59 = load double, ptr %.split.1, align 8
  %60 = load double, ptr %invariant.gep.1, align 8
  %61 = fmul double %59, %60
  %62 = fadd double %61, 0.000000e+00
  %63 = load double, ptr %49, align 8
  %64 = load double, ptr %gep.1.1, align 8
  %65 = fmul double %63, %64
  %66 = fadd double %62, %65
  %67 = load double, ptr %54, align 8
  %68 = load double, ptr %gep.2.1, align 8
  %69 = fmul double %67, %68
  %70 = fadd double %66, %69
  %71 = getelementptr inbounds nuw i8, ptr %4, i64 32
  store double %70, ptr %71, align 8
  %72 = load double, ptr %.split.1, align 8
  %73 = load double, ptr %invariant.gep.2, align 8
  %74 = fmul double %72, %73
  %75 = fadd double %74, 0.000000e+00
  %76 = load double, ptr %49, align 8
  %77 = load double, ptr %gep.1.2, align 8
  %78 = fmul double %76, %77
  %79 = fadd double %75, %78
  %80 = load double, ptr %54, align 8
  %81 = load double, ptr %gep.2.2, align 8
  %82 = fmul double %80, %81
  %83 = fadd double %79, %82
  %84 = getelementptr inbounds nuw i8, ptr %4, i64 40
  store double %83, ptr %84, align 8
  %.split.2 = getelementptr inbounds nuw i8, ptr %2, i64 48
  %.split10.2 = getelementptr inbounds nuw i8, ptr %4, i64 48
  %85 = load double, ptr %.split.2, align 8
  %86 = load double, ptr %3, align 8
  %87 = fmul double %85, %86
  %88 = fadd double %87, 0.000000e+00
  %89 = getelementptr inbounds nuw i8, ptr %2, i64 56
  %90 = load double, ptr %89, align 8
  %91 = load double, ptr %gep.1, align 8
  %92 = fmul double %90, %91
  %93 = fadd double %88, %92
  %94 = getelementptr inbounds nuw i8, ptr %2, i64 64
  %95 = load double, ptr %94, align 8
  %96 = load double, ptr %gep.2, align 8
  %97 = fmul double %95, %96
  %98 = fadd double %93, %97
  store double %98, ptr %.split10.2, align 8
  %99 = load double, ptr %.split.2, align 8
  %100 = load double, ptr %invariant.gep.1, align 8
  %101 = fmul double %99, %100
  %102 = fadd double %101, 0.000000e+00
  %103 = load double, ptr %89, align 8
  %104 = load double, ptr %gep.1.1, align 8
  %105 = fmul double %103, %104
  %106 = fadd double %102, %105
  %107 = load double, ptr %94, align 8
  %108 = load double, ptr %gep.2.1, align 8
  %109 = fmul double %107, %108
  %110 = fadd double %106, %109
  %111 = getelementptr inbounds nuw i8, ptr %4, i64 56
  store double %110, ptr %111, align 8
  %112 = load double, ptr %.split.2, align 8
  %113 = load double, ptr %invariant.gep.2, align 8
  %114 = fmul double %112, %113
  %115 = fadd double %114, 0.000000e+00
  %116 = load double, ptr %89, align 8
  %117 = load double, ptr %gep.1.2, align 8
  %118 = fmul double %116, %117
  %119 = fadd double %115, %118
  %120 = load double, ptr %94, align 8
  %121 = load double, ptr %gep.2.2, align 8
  %122 = fmul double %120, %121
  %123 = fadd double %119, %122
  %124 = getelementptr inbounds nuw i8, ptr %4, i64 64
  store double %123, ptr %124, align 8
  %invar.inc = add nuw nsw i64 %dot.5348.bdot.invar_address.015, 1
  %exitcond = icmp eq i64 %invar.inc, 14
  br i1 %exitcond, label %return, label %dot.5348.bdot.loop_body, !llvm.loop !5

return:                                           ; preds = %dot.5348.bdot.loop_body
  ret ptr null
}

attributes #0 = { nofree norecurse nosync nounwind memory(readwrite, inaccessiblemem: none, target_mem0: none, target_mem1: none) uwtable "frame-pointer"="all" "prefer-vector-width"="256" }

!xla_cpu_memory_region_name = !{!0}
!llvm.module.flags = !{!1}

!0 = !{!"xla_cpu_emitter__dot_kernel_emitter__hlo_opcode__dot"}
!1 = !{i32 1, !"xla_dylib_index", i64 0}
!2 = !{}
!3 = !{i64 1008}
!4 = !{i64 64}
!5 = distinct !{!5, !6, !7}
!6 = !{!"llvm.loop.unroll.disable"}
!7 = !{!"llvm.loop.vectorize.enable", i1 false}
