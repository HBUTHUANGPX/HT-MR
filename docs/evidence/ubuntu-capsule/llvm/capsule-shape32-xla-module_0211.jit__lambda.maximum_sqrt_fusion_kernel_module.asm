
/home/ubuntu/HPX_LOCO_2/htmr-oracle/capsule-shape32-xla/module_0211.jit__lambda.obj-file.maximum_sqrt_fusion_kernel_module.o:     file format elf64-x86-64


Disassembly of section .ltext:

0000000000000000 <maximum_sqrt_fusion>:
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
  3b:	48 be 00 00 00 00 00 	movabs $0x0,%rsi
  42:	00 00 00 
  45:	c4 e2 7d 19 1e       	vbroadcastsd (%rsi),%ymm3
  4a:	66 0f 1f 44 00 00    	nopw   0x0(%rax,%rax,1)
  50:	62 f1 fd 48 10 20    	vmovupd (%rax),%zmm4
  56:	c5 fd 10 68 40       	vmovupd 0x40(%rax),%ymm5
  5b:	62 f1 fd 48 28 f4    	vmovapd %zmm4,%zmm6
  61:	62 f2 fd 48 7f f5    	vpermt2pd %zmm5,%zmm0,%zmm6
  67:	62 f1 fd 48 28 fc    	vmovapd %zmm4,%zmm7
  6d:	62 f2 f5 48 7f fd    	vpermt2pd %zmm5,%zmm1,%zmm7
  73:	c5 c5 59 ff          	vmulpd %ymm7,%ymm7,%ymm7
  77:	c4 e2 cd b8 fe       	vfmadd231pd %ymm6,%ymm6,%ymm7
  7c:	62 f2 ed 48 7f e5    	vpermt2pd %zmm5,%zmm2,%zmm4
  82:	c4 e2 dd a8 e7       	vfmadd213pd %ymm7,%ymm4,%ymm4
  87:	c5 e5 5f e4          	vmaxpd %ymm4,%ymm3,%ymm4
  8b:	c5 fd 51 e4          	vsqrtpd %ymm4,%ymm4
  8f:	c5 fd 11 24 d1       	vmovupd %ymm4,(%rcx,%rdx,8)
  94:	48 83 c2 04          	add    $0x4,%rdx
  98:	48 83 c0 60          	add    $0x60,%rax
  9c:	48 83 fa 20          	cmp    $0x20,%rdx
  a0:	75 ae                	jne    50 <maximum_sqrt_fusion+0x50>
  a2:	31 c0                	xor    %eax,%eax
  a4:	5d                   	pop    %rbp
  a5:	c5 f8 77             	vzeroupper
  a8:	c3                   	ret
