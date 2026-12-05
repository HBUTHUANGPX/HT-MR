
/home/ubuntu/HPX_LOCO_2/htmr-oracle/recorded-targets/dump/module_0213.jit_batched.obj-file.gather_reduce_fusion.1_kernel_module.o:     file format elf64-x86-64


Disassembly of section .ltext:

0000000000000000 <gather_reduce_fusion.1>:
   0:	55                   	push   %rbp
   1:	48 89 e5             	mov    %rsp,%rbp
   4:	48 8b 47 18          	mov    0x18(%rdi),%rax
   8:	48 8b 10             	mov    (%rax),%rdx
   b:	48 8b 48 10          	mov    0x10(%rax),%rcx
   f:	48 8b 40 20          	mov    0x20(%rax),%rax
  13:	8b 32                	mov    (%rdx),%esi
  15:	8b 7a 04             	mov    0x4(%rdx),%edi
  18:	44 8b 42 08          	mov    0x8(%rdx),%r8d
  1c:	44 8b 4a 0c          	mov    0xc(%rdx),%r9d
  20:	89 f2                	mov    %esi,%edx
  22:	c1 fa 1f             	sar    $0x1f,%edx
  25:	c4 e2 68 f2 f6       	andn   %esi,%edx,%esi
  2a:	83 fe 0d             	cmp    $0xd,%esi
  2d:	ba 0d 00 00 00       	mov    $0xd,%edx
  32:	0f 4d f2             	cmovge %edx,%esi
  35:	41 89 fa             	mov    %edi,%r10d
  38:	41 c1 fa 1f          	sar    $0x1f,%r10d
  3c:	c4 e2 28 f2 ff       	andn   %edi,%r10d,%edi
  41:	83 ff 04             	cmp    $0x4,%edi
  44:	41 ba 04 00 00 00    	mov    $0x4,%r10d
  4a:	41 0f 4d fa          	cmovge %r10d,%edi
  4e:	45 89 c3             	mov    %r8d,%r11d
  51:	41 c1 fb 1f          	sar    $0x1f,%r11d
  55:	c4 42 20 f2 c0       	andn   %r8d,%r11d,%r8d
  5a:	41 83 f8 0d          	cmp    $0xd,%r8d
  5e:	41 0f 4c d0          	cmovl  %r8d,%edx
  62:	45 89 c8             	mov    %r9d,%r8d
  65:	41 c1 f8 1f          	sar    $0x1f,%r8d
  69:	c4 42 38 f2 c1       	andn   %r9d,%r8d,%r8d
  6e:	41 83 f8 04          	cmp    $0x4,%r8d
  72:	45 0f 4c d0          	cmovl  %r8d,%r10d
  76:	48 8d 3c f9          	lea    (%rcx,%rdi,8),%rdi
  7a:	6b f6 38             	imul   $0x38,%esi,%esi
  7d:	41 b0 07             	mov    $0x7,%r8b
  80:	c4 c1 7b 92 c8       	kmovd  %r8d,%k1
  85:	62 f1 fd a9 10 04 3e 	vmovupd (%rsi,%rdi,1),%ymm0{%k1}{z}
  8c:	c5 f1 57 c9          	vxorpd %xmm1,%xmm1,%xmm1
  90:	c5 fd 58 c1          	vaddpd %ymm1,%ymm0,%ymm0
  94:	4a 8d 0c d1          	lea    (%rcx,%r10,8),%rcx
  98:	6b d2 38             	imul   $0x38,%edx,%edx
  9b:	62 f1 fd a9 10 0c 0a 	vmovupd (%rdx,%rcx,1),%ymm1{%k1}{z}
  a2:	c5 fd 58 c1          	vaddpd %ymm1,%ymm0,%ymm0
  a6:	62 f1 fd 29 11 00    	vmovupd %ymm0,(%rax){%k1}
  ac:	31 c0                	xor    %eax,%eax
  ae:	5d                   	pop    %rbp
  af:	c5 f8 77             	vzeroupper
  b2:	c3                   	ret
