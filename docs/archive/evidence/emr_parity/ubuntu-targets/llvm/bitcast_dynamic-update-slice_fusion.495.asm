
/home/ubuntu/HPX_LOCO_2/htmr-oracle/recorded-targets/dump/module_0213.jit_batched.obj-file.bitcast_dynamic-update-slice_fusion.495_kernel_module.o:     file format elf64-x86-64


Disassembly of section .ltext:

0000000000000000 <bitcast_dynamic-update-slice_fusion.495>:
   0:	55                   	push   %rbp
   1:	48 89 e5             	mov    %rsp,%rbp
   4:	48 8b 7f 18          	mov    0x18(%rdi),%rdi
   8:	48 8b 07             	mov    (%rdi),%rax
   b:	48 8b 4f 10          	mov    0x10(%rdi),%rcx
   f:	48 8b 57 20          	mov    0x20(%rdi),%rdx
  13:	48 8b 77 30          	mov    0x30(%rdi),%rsi
  17:	48 8b 7f 40          	mov    0x40(%rdi),%rdi
  1b:	48 83 c6 10          	add    $0x10,%rsi
  1f:	45 31 c0             	xor    %r8d,%r8d
  22:	49 b9 00 00 00 00 00 	movabs $0x0,%r9
  29:	00 00 00 
  2c:	c4 c1 7b 10 01       	vmovsd (%r9),%xmm0
  31:	e9 86 00 00 00       	jmp    bc <bitcast_dynamic-update-slice_fusion.495+0xbc>
  36:	66 2e 0f 1f 84 00 00 	cs nopw 0x0(%rax,%rax,1)
  3d:	00 00 00 
  40:	c5 fb 10 52 08       	vmovsd 0x8(%rdx),%xmm2
  45:	c5 fb 10 09          	vmovsd (%rcx),%xmm1
  49:	c5 fb 10 59 08       	vmovsd 0x8(%rcx),%xmm3
  4e:	c5 fb 10 66 f0       	vmovsd -0x10(%rsi),%xmm4
  53:	c4 e2 f1 bd e0       	vfnmadd231sd %xmm0,%xmm1,%xmm4
  58:	c5 fb 59 2a          	vmulsd (%rdx),%xmm0,%xmm5
  5c:	c5 f3 59 cd          	vmulsd %xmm5,%xmm1,%xmm1
  60:	c4 e2 e9 b9 cc       	vfmadd231sd %xmm4,%xmm2,%xmm1
  65:	c4 a1 7b 11 0c 07    	vmovsd %xmm1,(%rdi,%r8,1)
  6b:	c5 fb 10 4e f8       	vmovsd -0x8(%rsi),%xmm1
  70:	c5 fb 59 22          	vmulsd (%rdx),%xmm0,%xmm4
  74:	c4 e2 e1 bd c8       	vfnmadd231sd %xmm0,%xmm3,%xmm1
  79:	c5 e3 59 dc          	vmulsd %xmm4,%xmm3,%xmm3
  7d:	c4 e2 e9 b9 d9       	vfmadd231sd %xmm1,%xmm2,%xmm3
  82:	c4 a1 7b 11 5c 07 08 	vmovsd %xmm3,0x8(%rdi,%r8,1)
  89:	c5 fb 10 49 10       	vmovsd 0x10(%rcx),%xmm1
  8e:	c5 fb 10 1e          	vmovsd (%rsi),%xmm3
  92:	c4 e2 f1 bd d8       	vfnmadd231sd %xmm0,%xmm1,%xmm3
  97:	c5 fb 59 22          	vmulsd (%rdx),%xmm0,%xmm4
  9b:	c5 f3 59 cc          	vmulsd %xmm4,%xmm1,%xmm1
  9f:	c4 e2 e9 b9 cb       	vfmadd231sd %xmm3,%xmm2,%xmm1
  a4:	c4 a1 7b 11 4c 07 10 	vmovsd %xmm1,0x10(%rdi,%r8,1)
  ab:	49 83 c0 18          	add    $0x18,%r8
  af:	48 83 c6 38          	add    $0x38,%rsi
  b3:	49 81 f8 50 01 00 00 	cmp    $0x150,%r8
  ba:	74 43                	je     ff <bitcast_dynamic-update-slice_fusion.495+0xff>
  bc:	4d 85 c0             	test   %r8,%r8
  bf:	0f 85 7b ff ff ff    	jne    40 <bitcast_dynamic-update-slice_fusion.495+0x40>
  c5:	c5 fb 59 0a          	vmulsd (%rdx),%xmm0,%xmm1
  c9:	c5 fb 10 11          	vmovsd (%rcx),%xmm2
  cd:	c5 fb 10 59 08       	vmovsd 0x8(%rcx),%xmm3
  d2:	c4 e2 f1 a9 10       	vfmadd213sd (%rax),%xmm1,%xmm2
  d7:	c4 a1 7b 11 14 07    	vmovsd %xmm2,(%rdi,%r8,1)
  dd:	c5 fb 59 0a          	vmulsd (%rdx),%xmm0,%xmm1
  e1:	c4 e2 e1 a9 48 08    	vfmadd213sd 0x8(%rax),%xmm3,%xmm1
  e7:	c4 a1 7b 11 4c 07 08 	vmovsd %xmm1,0x8(%rdi,%r8,1)
  ee:	c5 fb 59 12          	vmulsd (%rdx),%xmm0,%xmm2
  f2:	c5 fb 10 49 10       	vmovsd 0x10(%rcx),%xmm1
  f7:	c4 e2 e9 a9 48 10    	vfmadd213sd 0x10(%rax),%xmm2,%xmm1
  fd:	eb a5                	jmp    a4 <bitcast_dynamic-update-slice_fusion.495+0xa4>
  ff:	31 c0                	xor    %eax,%eax
 101:	5d                   	pop    %rbp
 102:	c3                   	ret
