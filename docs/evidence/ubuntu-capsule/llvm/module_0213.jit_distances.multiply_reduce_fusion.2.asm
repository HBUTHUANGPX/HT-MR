
/home/ubuntu/HPX_LOCO_2/htmr-oracle/capsule-xla/module_0213.jit_distances.obj-file.multiply_reduce_fusion.2_kernel_module.o:     file format elf64-x86-64


Disassembly of section .ltext:

0000000000000000 <multiply_reduce_fusion.2>:
   0:	55                   	push   %rbp
   1:	48 89 e5             	mov    %rsp,%rbp
   4:	48 8b 4f 18          	mov    0x18(%rdi),%rcx
   8:	48 8b 01             	mov    (%rcx),%rax
   b:	48 8b 49 10          	mov    0x10(%rcx),%rcx
   f:	31 d2                	xor    %edx,%edx
  11:	48 be 00 00 00 00 00 	movabs $0x0,%rsi
  18:	00 00 00 
  1b:	c5 fd 28 06          	vmovapd (%rsi),%ymm0
  1f:	48 be 00 00 00 00 00 	movabs $0x0,%rsi
  26:	00 00 00 
  29:	c5 fd 28 0e          	vmovapd (%rsi),%ymm1
  2d:	48 be 00 00 00 00 00 	movabs $0x0,%rsi
  34:	00 00 00 
  37:	c5 fd 28 16          	vmovapd (%rsi),%ymm2
  3b:	48 89 c6             	mov    %rax,%rsi
  3e:	66 90                	xchg   %ax,%ax
  40:	62 f1 fd 48 10 1e    	vmovupd (%rsi),%zmm3
  46:	c5 fd 10 66 40       	vmovupd 0x40(%rsi),%ymm4
  4b:	62 f1 fd 48 28 eb    	vmovapd %zmm3,%zmm5
  51:	62 f2 fd 48 7f ec    	vpermt2pd %zmm4,%zmm0,%zmm5
  57:	62 f1 fd 48 28 f3    	vmovapd %zmm3,%zmm6
  5d:	62 f2 f5 48 7f f4    	vpermt2pd %zmm4,%zmm1,%zmm6
  63:	c5 cd 59 f6          	vmulpd %ymm6,%ymm6,%ymm6
  67:	c4 e2 d5 b8 f5       	vfmadd231pd %ymm5,%ymm5,%ymm6
  6c:	62 f2 ed 48 7f dc    	vpermt2pd %zmm4,%zmm2,%zmm3
  72:	c4 e2 e5 a8 de       	vfmadd213pd %ymm6,%ymm3,%ymm3
  77:	c5 fd 11 1c d1       	vmovupd %ymm3,(%rcx,%rdx,8)
  7c:	48 83 c2 04          	add    $0x4,%rdx
  80:	48 83 c6 60          	add    $0x60,%rsi
  84:	48 81 fa 20 02 00 00 	cmp    $0x220,%rdx
  8b:	75 b3                	jne    40 <multiply_reduce_fusion.2+0x40>
  8d:	48 05 10 33 00 00    	add    $0x3310,%rax
  93:	31 d2                	xor    %edx,%edx
  95:	66 66 2e 0f 1f 84 00 	data16 cs nopw 0x0(%rax,%rax,1)
  9c:	00 00 00 00 
  a0:	c5 fb 10 40 f0       	vmovsd -0x10(%rax),%xmm0
  a5:	c5 fb 10 48 f8       	vmovsd -0x8(%rax),%xmm1
  aa:	c5 f3 59 c9          	vmulsd %xmm1,%xmm1,%xmm1
  ae:	c4 e2 f9 b9 c8       	vfmadd231sd %xmm0,%xmm0,%xmm1
  b3:	c5 fb 10 00          	vmovsd (%rax),%xmm0
  b7:	c4 e2 f9 a9 c1       	vfmadd213sd %xmm1,%xmm0,%xmm0
  bc:	c5 fb 11 84 d1 00 11 	vmovsd %xmm0,0x1100(%rcx,%rdx,8)
  c3:	00 00 
  c5:	48 ff c2             	inc    %rdx
  c8:	48 83 c0 18          	add    $0x18,%rax
  cc:	48 83 fa 01          	cmp    $0x1,%rdx
  d0:	75 ce                	jne    a0 <multiply_reduce_fusion.2+0xa0>
  d2:	31 c0                	xor    %eax,%eax
  d4:	5d                   	pop    %rbp
  d5:	c5 f8 77             	vzeroupper
  d8:	c3                   	ret
