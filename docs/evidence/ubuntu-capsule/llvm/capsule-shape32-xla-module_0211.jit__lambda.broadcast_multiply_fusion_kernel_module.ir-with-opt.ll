; ModuleID = '__compute_module_broadcast_multiply_fusion_kernel_module'
source_filename = "__compute_module_broadcast_multiply_fusion_kernel_module"
target datalayout = "e-m:e-p270:32:32-p271:32:32-p272:64:64-i64:64-i128:128-f80:128-n8:16:32:64-S128"
target triple = "x86_64-unknown-linux-gnu"

; Function Attrs: mustprogress nofree norecurse nosync nounwind willreturn memory(readwrite, target_mem0: none, target_mem1: none) uwtable
define noalias noundef ptr @broadcast_multiply_fusion(ptr readonly captures(none) %0) local_unnamed_addr #0 {
broadcast_multiply_fusion_wrapped.exit:
  %1 = getelementptr inbounds nuw i8, ptr %0, i64 24
  %2 = load ptr, ptr %1, align 8, !invariant.load !3
  %3 = load ptr, ptr %2, align 8, !invariant.load !3, !dereferenceable !4
  %4 = getelementptr inbounds nuw i8, ptr %2, i64 16
  %5 = load ptr, ptr %4, align 8, !invariant.load !3, !dereferenceable !4
  tail call void @llvm.experimental.noalias.scope.decl(metadata !5)
  tail call void @llvm.experimental.noalias.scope.decl(metadata !8)
  %6 = load double, ptr %3, align 8, !alias.scope !5, !noalias !8
  %7 = load double, ptr %5, align 8, !invariant.load !3, !alias.scope !8, !noalias !5
  %8 = fadd double %6, %7
  %9 = fmul double %8, 3.000000e+01
  store double %9, ptr %3, align 8, !alias.scope !5, !noalias !8
  %10 = getelementptr inbounds nuw i8, ptr %3, i64 8
  %11 = load double, ptr %10, align 8, !alias.scope !5, !noalias !8
  %12 = getelementptr inbounds nuw i8, ptr %5, i64 8
  %13 = load double, ptr %12, align 8, !invariant.load !3, !alias.scope !8, !noalias !5
  %14 = fadd double %11, %13
  %15 = fmul double %14, 3.000000e+01
  store double %15, ptr %10, align 8, !alias.scope !5, !noalias !8
  %16 = getelementptr inbounds nuw i8, ptr %3, i64 16
  %17 = load double, ptr %16, align 8, !alias.scope !5, !noalias !8
  %18 = getelementptr inbounds nuw i8, ptr %5, i64 16
  %19 = load double, ptr %18, align 8, !invariant.load !3, !alias.scope !8, !noalias !5
  %20 = fadd double %17, %19
  %21 = fmul double %20, 3.000000e+01
  store double %21, ptr %16, align 8, !alias.scope !5, !noalias !8
  %22 = getelementptr inbounds nuw i8, ptr %3, i64 24
  %23 = load double, ptr %22, align 8, !alias.scope !5, !noalias !8
  %24 = getelementptr inbounds nuw i8, ptr %5, i64 24
  %25 = load double, ptr %24, align 8, !invariant.load !3, !alias.scope !8, !noalias !5
  %26 = fadd double %23, %25
  %27 = fmul double %26, 3.000000e+01
  store double %27, ptr %22, align 8, !alias.scope !5, !noalias !8
  %28 = getelementptr inbounds nuw i8, ptr %3, i64 32
  %29 = load double, ptr %28, align 8, !alias.scope !5, !noalias !8
  %30 = getelementptr inbounds nuw i8, ptr %5, i64 32
  %31 = load double, ptr %30, align 8, !invariant.load !3, !alias.scope !8, !noalias !5
  %32 = fadd double %29, %31
  %33 = fmul double %32, 3.000000e+01
  store double %33, ptr %28, align 8, !alias.scope !5, !noalias !8
  %34 = getelementptr inbounds nuw i8, ptr %3, i64 40
  %35 = load double, ptr %34, align 8, !alias.scope !5, !noalias !8
  %36 = getelementptr inbounds nuw i8, ptr %5, i64 40
  %37 = load double, ptr %36, align 8, !invariant.load !3, !alias.scope !8, !noalias !5
  %38 = fadd double %35, %37
  %39 = fmul double %38, 3.000000e+01
  store double %39, ptr %34, align 8, !alias.scope !5, !noalias !8
  %40 = getelementptr inbounds nuw i8, ptr %3, i64 48
  %41 = load double, ptr %40, align 8, !alias.scope !5, !noalias !8
  %42 = getelementptr inbounds nuw i8, ptr %5, i64 48
  %43 = load double, ptr %42, align 8, !invariant.load !3, !alias.scope !8, !noalias !5
  %44 = fadd double %41, %43
  %45 = fmul double %44, 3.000000e+01
  store double %45, ptr %40, align 8, !alias.scope !5, !noalias !8
  %46 = getelementptr inbounds nuw i8, ptr %3, i64 56
  %47 = load double, ptr %46, align 8, !alias.scope !5, !noalias !8
  %48 = getelementptr inbounds nuw i8, ptr %5, i64 56
  %49 = load double, ptr %48, align 8, !invariant.load !3, !alias.scope !8, !noalias !5
  %50 = fadd double %47, %49
  %51 = fmul double %50, 3.000000e+01
  store double %51, ptr %46, align 8, !alias.scope !5, !noalias !8
  %52 = getelementptr inbounds nuw i8, ptr %3, i64 64
  %53 = load double, ptr %52, align 8, !alias.scope !5, !noalias !8
  %54 = getelementptr inbounds nuw i8, ptr %5, i64 64
  %55 = load double, ptr %54, align 8, !invariant.load !3, !alias.scope !8, !noalias !5
  %56 = fadd double %53, %55
  %57 = fmul double %56, 3.000000e+01
  store double %57, ptr %52, align 8, !alias.scope !5, !noalias !8
  %58 = getelementptr inbounds nuw i8, ptr %3, i64 72
  %59 = load double, ptr %58, align 8, !alias.scope !5, !noalias !8
  %60 = getelementptr inbounds nuw i8, ptr %5, i64 72
  %61 = load double, ptr %60, align 8, !invariant.load !3, !alias.scope !8, !noalias !5
  %62 = fadd double %59, %61
  %63 = fmul double %62, 3.000000e+01
  store double %63, ptr %58, align 8, !alias.scope !5, !noalias !8
  %64 = getelementptr inbounds nuw i8, ptr %3, i64 80
  %65 = load double, ptr %64, align 8, !alias.scope !5, !noalias !8
  %66 = getelementptr inbounds nuw i8, ptr %5, i64 80
  %67 = load double, ptr %66, align 8, !invariant.load !3, !alias.scope !8, !noalias !5
  %68 = fadd double %65, %67
  %69 = fmul double %68, 3.000000e+01
  store double %69, ptr %64, align 8, !alias.scope !5, !noalias !8
  %70 = getelementptr inbounds nuw i8, ptr %3, i64 88
  %71 = load double, ptr %70, align 8, !alias.scope !5, !noalias !8
  %72 = getelementptr inbounds nuw i8, ptr %5, i64 88
  %73 = load double, ptr %72, align 8, !invariant.load !3, !alias.scope !8, !noalias !5
  %74 = fadd double %71, %73
  %75 = fmul double %74, 3.000000e+01
  store double %75, ptr %70, align 8, !alias.scope !5, !noalias !8
  %76 = getelementptr inbounds nuw i8, ptr %3, i64 96
  %77 = load double, ptr %76, align 8, !alias.scope !5, !noalias !8
  %78 = getelementptr inbounds nuw i8, ptr %5, i64 96
  %79 = load double, ptr %78, align 8, !invariant.load !3, !alias.scope !8, !noalias !5
  %80 = fadd double %77, %79
  %81 = fmul double %80, 3.000000e+01
  store double %81, ptr %76, align 8, !alias.scope !5, !noalias !8
  %82 = getelementptr inbounds nuw i8, ptr %3, i64 104
  %83 = load double, ptr %82, align 8, !alias.scope !5, !noalias !8
  %84 = getelementptr inbounds nuw i8, ptr %5, i64 104
  %85 = load double, ptr %84, align 8, !invariant.load !3, !alias.scope !8, !noalias !5
  %86 = fadd double %83, %85
  %87 = fmul double %86, 3.000000e+01
  store double %87, ptr %82, align 8, !alias.scope !5, !noalias !8
  %88 = getelementptr inbounds nuw i8, ptr %3, i64 112
  %89 = load double, ptr %88, align 8, !alias.scope !5, !noalias !8
  %90 = getelementptr inbounds nuw i8, ptr %5, i64 112
  %91 = load double, ptr %90, align 8, !invariant.load !3, !alias.scope !8, !noalias !5
  %92 = fadd double %89, %91
  %93 = fmul double %92, 3.000000e+01
  store double %93, ptr %88, align 8, !alias.scope !5, !noalias !8
  %94 = getelementptr inbounds nuw i8, ptr %3, i64 120
  %95 = load double, ptr %94, align 8, !alias.scope !5, !noalias !8
  %96 = getelementptr inbounds nuw i8, ptr %5, i64 120
  %97 = load double, ptr %96, align 8, !invariant.load !3, !alias.scope !8, !noalias !5
  %98 = fadd double %95, %97
  %99 = fmul double %98, 3.000000e+01
  store double %99, ptr %94, align 8, !alias.scope !5, !noalias !8
  %100 = getelementptr inbounds nuw i8, ptr %3, i64 128
  %101 = load double, ptr %100, align 8, !alias.scope !5, !noalias !8
  %102 = getelementptr inbounds nuw i8, ptr %5, i64 128
  %103 = load double, ptr %102, align 8, !invariant.load !3, !alias.scope !8, !noalias !5
  %104 = fadd double %101, %103
  %105 = fmul double %104, 3.000000e+01
  store double %105, ptr %100, align 8, !alias.scope !5, !noalias !8
  %106 = getelementptr inbounds nuw i8, ptr %3, i64 136
  %107 = load double, ptr %106, align 8, !alias.scope !5, !noalias !8
  %108 = getelementptr inbounds nuw i8, ptr %5, i64 136
  %109 = load double, ptr %108, align 8, !invariant.load !3, !alias.scope !8, !noalias !5
  %110 = fadd double %107, %109
  %111 = fmul double %110, 3.000000e+01
  store double %111, ptr %106, align 8, !alias.scope !5, !noalias !8
  %112 = getelementptr inbounds nuw i8, ptr %3, i64 144
  %113 = load double, ptr %112, align 8, !alias.scope !5, !noalias !8
  %114 = getelementptr inbounds nuw i8, ptr %5, i64 144
  %115 = load double, ptr %114, align 8, !invariant.load !3, !alias.scope !8, !noalias !5
  %116 = fadd double %113, %115
  %117 = fmul double %116, 3.000000e+01
  store double %117, ptr %112, align 8, !alias.scope !5, !noalias !8
  %118 = getelementptr inbounds nuw i8, ptr %3, i64 152
  %119 = load double, ptr %118, align 8, !alias.scope !5, !noalias !8
  %120 = getelementptr inbounds nuw i8, ptr %5, i64 152
  %121 = load double, ptr %120, align 8, !invariant.load !3, !alias.scope !8, !noalias !5
  %122 = fadd double %119, %121
  %123 = fmul double %122, 3.000000e+01
  store double %123, ptr %118, align 8, !alias.scope !5, !noalias !8
  %124 = getelementptr inbounds nuw i8, ptr %3, i64 160
  %125 = load double, ptr %124, align 8, !alias.scope !5, !noalias !8
  %126 = getelementptr inbounds nuw i8, ptr %5, i64 160
  %127 = load double, ptr %126, align 8, !invariant.load !3, !alias.scope !8, !noalias !5
  %128 = fadd double %125, %127
  %129 = fmul double %128, 3.000000e+01
  store double %129, ptr %124, align 8, !alias.scope !5, !noalias !8
  %130 = getelementptr inbounds nuw i8, ptr %3, i64 168
  %131 = load double, ptr %130, align 8, !alias.scope !5, !noalias !8
  %132 = getelementptr inbounds nuw i8, ptr %5, i64 168
  %133 = load double, ptr %132, align 8, !invariant.load !3, !alias.scope !8, !noalias !5
  %134 = fadd double %131, %133
  %135 = fmul double %134, 3.000000e+01
  store double %135, ptr %130, align 8, !alias.scope !5, !noalias !8
  %136 = getelementptr inbounds nuw i8, ptr %3, i64 176
  %137 = load double, ptr %136, align 8, !alias.scope !5, !noalias !8
  %138 = getelementptr inbounds nuw i8, ptr %5, i64 176
  %139 = load double, ptr %138, align 8, !invariant.load !3, !alias.scope !8, !noalias !5
  %140 = fadd double %137, %139
  %141 = fmul double %140, 3.000000e+01
  store double %141, ptr %136, align 8, !alias.scope !5, !noalias !8
  %142 = getelementptr inbounds nuw i8, ptr %3, i64 184
  %143 = load double, ptr %142, align 8, !alias.scope !5, !noalias !8
  %144 = getelementptr inbounds nuw i8, ptr %5, i64 184
  %145 = load double, ptr %144, align 8, !invariant.load !3, !alias.scope !8, !noalias !5
  %146 = fadd double %143, %145
  %147 = fmul double %146, 3.000000e+01
  store double %147, ptr %142, align 8, !alias.scope !5, !noalias !8
  %148 = getelementptr inbounds nuw i8, ptr %3, i64 192
  %149 = load double, ptr %148, align 8, !alias.scope !5, !noalias !8
  %150 = getelementptr inbounds nuw i8, ptr %5, i64 192
  %151 = load double, ptr %150, align 8, !invariant.load !3, !alias.scope !8, !noalias !5
  %152 = fadd double %149, %151
  %153 = fmul double %152, 3.000000e+01
  store double %153, ptr %148, align 8, !alias.scope !5, !noalias !8
  %154 = getelementptr inbounds nuw i8, ptr %3, i64 200
  %155 = load double, ptr %154, align 8, !alias.scope !5, !noalias !8
  %156 = getelementptr inbounds nuw i8, ptr %5, i64 200
  %157 = load double, ptr %156, align 8, !invariant.load !3, !alias.scope !8, !noalias !5
  %158 = fadd double %155, %157
  %159 = fmul double %158, 3.000000e+01
  store double %159, ptr %154, align 8, !alias.scope !5, !noalias !8
  %160 = getelementptr inbounds nuw i8, ptr %3, i64 208
  %161 = load double, ptr %160, align 8, !alias.scope !5, !noalias !8
  %162 = getelementptr inbounds nuw i8, ptr %5, i64 208
  %163 = load double, ptr %162, align 8, !invariant.load !3, !alias.scope !8, !noalias !5
  %164 = fadd double %161, %163
  %165 = fmul double %164, 3.000000e+01
  store double %165, ptr %160, align 8, !alias.scope !5, !noalias !8
  %166 = getelementptr inbounds nuw i8, ptr %3, i64 216
  %167 = load double, ptr %166, align 8, !alias.scope !5, !noalias !8
  %168 = getelementptr inbounds nuw i8, ptr %5, i64 216
  %169 = load double, ptr %168, align 8, !invariant.load !3, !alias.scope !8, !noalias !5
  %170 = fadd double %167, %169
  %171 = fmul double %170, 3.000000e+01
  store double %171, ptr %166, align 8, !alias.scope !5, !noalias !8
  %172 = getelementptr inbounds nuw i8, ptr %3, i64 224
  %173 = load double, ptr %172, align 8, !alias.scope !5, !noalias !8
  %174 = getelementptr inbounds nuw i8, ptr %5, i64 224
  %175 = load double, ptr %174, align 8, !invariant.load !3, !alias.scope !8, !noalias !5
  %176 = fadd double %173, %175
  %177 = fmul double %176, 3.000000e+01
  store double %177, ptr %172, align 8, !alias.scope !5, !noalias !8
  %178 = getelementptr inbounds nuw i8, ptr %3, i64 232
  %179 = load double, ptr %178, align 8, !alias.scope !5, !noalias !8
  %180 = getelementptr inbounds nuw i8, ptr %5, i64 232
  %181 = load double, ptr %180, align 8, !invariant.load !3, !alias.scope !8, !noalias !5
  %182 = fadd double %179, %181
  %183 = fmul double %182, 3.000000e+01
  store double %183, ptr %178, align 8, !alias.scope !5, !noalias !8
  %184 = getelementptr inbounds nuw i8, ptr %3, i64 240
  %185 = load double, ptr %184, align 8, !alias.scope !5, !noalias !8
  %186 = getelementptr inbounds nuw i8, ptr %5, i64 240
  %187 = load double, ptr %186, align 8, !invariant.load !3, !alias.scope !8, !noalias !5
  %188 = fadd double %185, %187
  %189 = fmul double %188, 3.000000e+01
  store double %189, ptr %184, align 8, !alias.scope !5, !noalias !8
  %190 = getelementptr inbounds nuw i8, ptr %3, i64 248
  %191 = load double, ptr %190, align 8, !alias.scope !5, !noalias !8
  %192 = getelementptr inbounds nuw i8, ptr %5, i64 248
  %193 = load double, ptr %192, align 8, !invariant.load !3, !alias.scope !8, !noalias !5
  %194 = fadd double %191, %193
  %195 = fmul double %194, 3.000000e+01
  store double %195, ptr %190, align 8, !alias.scope !5, !noalias !8
  ret ptr null
}

; Function Attrs: mustprogress nocallback nofree nosync nounwind willreturn memory(inaccessiblemem: readwrite)
declare void @llvm.experimental.noalias.scope.decl(metadata) #1

attributes #0 = { mustprogress nofree norecurse nosync nounwind willreturn memory(readwrite, target_mem0: none, target_mem1: none) uwtable "frame-pointer"="all" "prefer-vector-width"="256" }
attributes #1 = { mustprogress nocallback nofree nosync nounwind willreturn memory(inaccessiblemem: readwrite) }

!llvm.module.flags = !{!0, !1}
!xla_cpu_memory_region_name = !{!2}

!0 = !{i32 2, !"Debug Info Version", i32 3}
!1 = !{i32 1, !"xla_dylib_index", i64 8}
!2 = !{!"xla_cpu_emitter__loop_fusion_kernel_emitter__hlo_opcode__fusion"}
!3 = !{}
!4 = !{i64 256}
!5 = !{!6}
!6 = distinct !{!6, !7, !"broadcast_multiply_fusion_wrapped: argument 0"}
!7 = distinct !{!7, !"broadcast_multiply_fusion_wrapped"}
!8 = !{!9}
!9 = distinct !{!9, !7, !"broadcast_multiply_fusion_wrapped: argument 1"}
