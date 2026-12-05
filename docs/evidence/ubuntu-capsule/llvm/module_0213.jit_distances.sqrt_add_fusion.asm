
/home/ubuntu/HPX_LOCO_2/htmr-oracle/capsule-xla/module_0213.jit_distances.obj-file.sqrt_add_fusion_kernel_module.o:     file format elf64-x86-64


Disassembly of section .ltext:

0000000000000000 <sqrt_add_fusion>:
   0:	55                   	push   %rbp
   1:	48 89 e5             	mov    %rsp,%rbp
   4:	48 8b 77 18          	mov    0x18(%rdi),%rsi
   8:	48 8b 06             	mov    (%rsi),%rax
   b:	48 8b 4e 10          	mov    0x10(%rsi),%rcx
   f:	48 8b 56 20          	mov    0x20(%rsi),%rdx
  13:	48 8b 76 30          	mov    0x30(%rsi),%rsi
  17:	31 ff                	xor    %edi,%edi
  19:	49 b8 00 00 00 00 00 	movabs $0x0,%r8
  20:	00 00 00 
  23:	c4 c1 7d 28 00       	vmovapd (%r8),%ymm0
  28:	49 b8 00 00 00 00 00 	movabs $0x0,%r8
  2f:	00 00 00 
  32:	c4 c1 7d 28 08       	vmovapd (%r8),%ymm1
  37:	49 b8 00 00 00 00 00 	movabs $0x0,%r8
  3e:	00 00 00 
  41:	c4 c1 7d 28 10       	vmovapd (%r8),%ymm2
  46:	49 b8 00 00 00 00 00 	movabs $0x0,%r8
  4d:	00 00 00 
  50:	c4 c2 7d 19 18       	vbroadcastsd (%r8),%ymm3
  55:	45 31 c9             	xor    %r9d,%r9d
  58:	0f 1f 84 00 00 00 00 	nopl   0x0(%rax,%rax,1)
  5f:	00 
  60:	62 f1 fd 48 10 24 39 	vmovupd (%rcx,%rdi,1),%zmm4
  67:	c5 fd 10 6c 39 40    	vmovupd 0x40(%rcx,%rdi,1),%ymm5
  6d:	c5 d5 5c 6c 3a 40    	vsubpd 0x40(%rdx,%rdi,1),%ymm5,%ymm5
  73:	62 f1 dd 48 5c 24 3a 	vsubpd (%rdx,%rdi,1),%zmm4,%zmm4
  7a:	62 f1 dd 48 59 e4    	vmulpd %zmm4,%zmm4,%zmm4
  80:	62 f1 d5 48 59 ed    	vmulpd %zmm5,%zmm5,%zmm5
  86:	62 f1 fd 48 28 f4    	vmovapd %zmm4,%zmm6
  8c:	62 f2 fd 48 7f f5    	vpermt2pd %zmm5,%zmm0,%zmm6
  92:	62 f1 fd 48 28 fc    	vmovapd %zmm4,%zmm7
  98:	62 f2 f5 48 7f fd    	vpermt2pd %zmm5,%zmm1,%zmm7
  9e:	c5 cd 58 f7          	vaddpd %ymm7,%ymm6,%ymm6
  a2:	62 f2 ed 48 7f e5    	vpermt2pd %zmm5,%zmm2,%zmm4
  a8:	c5 cd 58 e4          	vaddpd %ymm4,%ymm6,%ymm4
  ac:	c5 e5 5f e4          	vmaxpd %ymm4,%ymm3,%ymm4
  b0:	c5 fd 51 e4          	vsqrtpd %ymm4,%ymm4
  b4:	c4 a1 5d 58 24 c8    	vaddpd (%rax,%r9,8),%ymm4,%ymm4
  ba:	c4 a1 7d 11 24 ce    	vmovupd %ymm4,(%rsi,%r9,8)
  c0:	49 83 c1 04          	add    $0x4,%r9
  c4:	48 83 c7 60          	add    $0x60,%rdi
  c8:	49 81 f9 20 02 00 00 	cmp    $0x220,%r9
  cf:	75 8f                	jne    60 <sqrt_add_fusion+0x60>
  d1:	31 ff                	xor    %edi,%edi
  d3:	c4 c1 7b 10 00       	vmovsd (%r8),%xmm0
  d8:	45 31 c0             	xor    %r8d,%r8d
  db:	0f 1f 44 00 00       	nopl   0x0(%rax,%rax,1)
  e0:	c5 fb 10 8c 39 00 33 	vmovsd 0x3300(%rcx,%rdi,1),%xmm1
  e7:	00 00 
  e9:	c5 fb 10 94 39 08 33 	vmovsd 0x3308(%rcx,%rdi,1),%xmm2
  f0:	00 00 
  f2:	c5 f3 5c 8c 3a 00 33 	vsubsd 0x3300(%rdx,%rdi,1),%xmm1,%xmm1
  f9:	00 00 
  fb:	c5 eb 5c 94 3a 08 33 	vsubsd 0x3308(%rdx,%rdi,1),%xmm2,%xmm2
 102:	00 00 
 104:	c5 eb 59 d2          	vmulsd %xmm2,%xmm2,%xmm2
 108:	c4 e2 f1 b9 d1       	vfmadd231sd %xmm1,%xmm1,%xmm2
 10d:	c5 fb 10 8c 39 10 33 	vmovsd 0x3310(%rcx,%rdi,1),%xmm1
 114:	00 00 
 116:	c5 f3 5c 8c 3a 10 33 	vsubsd 0x3310(%rdx,%rdi,1),%xmm1,%xmm1
 11d:	00 00 
 11f:	c4 e2 f1 a9 ca       	vfmadd213sd %xmm2,%xmm1,%xmm1
 124:	c5 fb 5f c9          	vmaxsd %xmm1,%xmm0,%xmm1
 128:	c5 f3 51 c9          	vsqrtsd %xmm1,%xmm1,%xmm1
 12c:	c4 a1 73 58 8c c0 00 	vaddsd 0x1100(%rax,%r8,8),%xmm1,%xmm1
 133:	11 00 00 
 136:	c4 a1 7b 11 8c c6 00 	vmovsd %xmm1,0x1100(%rsi,%r8,8)
 13d:	11 00 00 
 140:	49 ff c0             	inc    %r8
 143:	48 83 c7 18          	add    $0x18,%rdi
 147:	49 83 f8 01          	cmp    $0x1,%r8
 14b:	75 93                	jne    e0 <sqrt_add_fusion+0xe0>
 14d:	31 c0                	xor    %eax,%eax
 14f:	5d                   	pop    %rbp
 150:	c5 f8 77             	vzeroupper
 153:	c3                   	ret
