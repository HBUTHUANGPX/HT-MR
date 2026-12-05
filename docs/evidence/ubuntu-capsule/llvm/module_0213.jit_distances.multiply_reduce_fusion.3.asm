
/home/ubuntu/HPX_LOCO_2/htmr-oracle/capsule-xla/module_0213.jit_distances.obj-file.multiply_reduce_fusion.3_kernel_module.o:     file format elf64-x86-64


Disassembly of section .ltext:

0000000000000000 <multiply_reduce_fusion.3>:
   0:	55                   	push   %rbp
   1:	48 89 e5             	mov    %rsp,%rbp
   4:	48 8b 57 18          	mov    0x18(%rdi),%rdx
   8:	48 8b 02             	mov    (%rdx),%rax
   b:	48 8b 4a 10          	mov    0x10(%rdx),%rcx
   f:	48 8b 52 20          	mov    0x20(%rdx),%rdx
  13:	31 f6                	xor    %esi,%esi
  15:	48 bf 00 00 00 00 00 	movabs $0x0,%rdi
  1c:	00 00 00 
  1f:	c5 fd 28 07          	vmovapd (%rdi),%ymm0
  23:	c5 f1 57 c9          	vxorpd %xmm1,%xmm1,%xmm1
  27:	48 bf 00 00 00 00 00 	movabs $0x0,%rdi
  2e:	00 00 00 
  31:	c5 fd 28 17          	vmovapd (%rdi),%ymm2
  35:	48 bf 00 00 00 00 00 	movabs $0x0,%rdi
  3c:	00 00 00 
  3f:	c5 fd 28 1f          	vmovapd (%rdi),%ymm3
  43:	48 89 d7             	mov    %rdx,%rdi
  46:	66 2e 0f 1f 84 00 00 	cs nopw 0x0(%rax,%rax,1)
  4d:	00 00 00 
  50:	62 f1 fd 48 10 24 f0 	vmovupd (%rax,%rsi,8),%zmm4
  57:	c5 fd 10 6c f0 40    	vmovupd 0x40(%rax,%rsi,8),%ymm5
  5d:	62 f1 fd 48 10 34 f1 	vmovupd (%rcx,%rsi,8),%zmm6
  64:	c5 fd 10 7c f1 40    	vmovupd 0x40(%rcx,%rsi,8),%ymm7
  6a:	62 71 fd 48 28 c4    	vmovapd %zmm4,%zmm8
  70:	62 72 fd 48 7f c5    	vpermt2pd %zmm5,%zmm0,%zmm8
  76:	62 71 fd 48 28 ce    	vmovapd %zmm6,%zmm9
  7c:	62 72 fd 48 7f cf    	vpermt2pd %zmm7,%zmm0,%zmm9
  82:	c4 62 bd a8 c9       	vfmadd213pd %ymm1,%ymm8,%ymm9
  87:	62 71 fd 48 28 c4    	vmovapd %zmm4,%zmm8
  8d:	62 72 ed 48 7f c5    	vpermt2pd %zmm5,%zmm2,%zmm8
  93:	62 71 fd 48 28 d6    	vmovapd %zmm6,%zmm10
  99:	62 72 ed 48 7f d7    	vpermt2pd %zmm7,%zmm2,%zmm10
  9f:	c4 42 bd a8 d1       	vfmadd213pd %ymm9,%ymm8,%ymm10
  a4:	62 f2 e5 48 7f e5    	vpermt2pd %zmm5,%zmm3,%zmm4
  aa:	62 f2 e5 48 7f f7    	vpermt2pd %zmm7,%zmm3,%zmm6
  b0:	c4 c2 dd a8 f2       	vfmadd213pd %ymm10,%ymm4,%ymm6
  b5:	c5 fd 11 37          	vmovupd %ymm6,(%rdi)
  b9:	48 83 c6 0c          	add    $0xc,%rsi
  bd:	48 83 c7 20          	add    $0x20,%rdi
  c1:	48 81 fe 60 06 00 00 	cmp    $0x660,%rsi
  c8:	75 86                	jne    50 <multiply_reduce_fusion.3+0x50>
  ca:	48 81 c2 00 11 00 00 	add    $0x1100,%rdx
  d1:	31 f6                	xor    %esi,%esi
  d3:	c5 f9 57 c0          	vxorpd %xmm0,%xmm0,%xmm0
  d7:	66 0f 1f 84 00 00 00 	nopw   0x0(%rax,%rax,1)
  de:	00 00 
  e0:	c5 fb 10 8c f0 00 33 	vmovsd 0x3300(%rax,%rsi,8),%xmm1
  e7:	00 00 
  e9:	c4 e2 f9 99 8c f1 00 	vfmadd132sd 0x3300(%rcx,%rsi,8),%xmm0,%xmm1
  f0:	33 00 00 
  f3:	c5 fb 10 94 f0 08 33 	vmovsd 0x3308(%rax,%rsi,8),%xmm2
  fa:	00 00 
  fc:	c4 e2 e9 b9 8c f1 08 	vfmadd231sd 0x3308(%rcx,%rsi,8),%xmm2,%xmm1
 103:	33 00 00 
 106:	c5 fb 10 94 f0 10 33 	vmovsd 0x3310(%rax,%rsi,8),%xmm2
 10d:	00 00 
 10f:	c4 e2 f1 99 94 f1 10 	vfmadd132sd 0x3310(%rcx,%rsi,8),%xmm1,%xmm2
 116:	33 00 00 
 119:	c5 fb 11 12          	vmovsd %xmm2,(%rdx)
 11d:	48 83 c6 03          	add    $0x3,%rsi
 121:	48 83 c2 08          	add    $0x8,%rdx
 125:	48 83 fe 03          	cmp    $0x3,%rsi
 129:	75 b5                	jne    e0 <multiply_reduce_fusion.3+0xe0>
 12b:	31 c0                	xor    %eax,%eax
 12d:	5d                   	pop    %rbp
 12e:	c5 f8 77             	vzeroupper
 131:	c3                   	ret
