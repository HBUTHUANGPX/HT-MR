
/home/ubuntu/HPX_LOCO_2/htmr-oracle/capsule-xla/module_0215.jit__lambda.obj-file.dot_general.67_elemental_kernel_module.o:     file format elf64-x86-64


Disassembly of section .ltext:

0000000000000000 <dot_general.67_kernel>:
   0:	55                   	push   %rbp
   1:	48 89 e5             	mov    %rsp,%rbp
   4:	41 56                	push   %r14
   6:	53                   	push   %rbx
   7:	48 8b 47 08          	mov    0x8(%rdi),%rax
   b:	48 8b 57 18          	mov    0x18(%rdi),%rdx
   f:	4c 8b 40 08          	mov    0x8(%rax),%r8
  13:	48 8b 02             	mov    (%rdx),%rax
  16:	48 8b 4a 10          	mov    0x10(%rdx),%rcx
  1a:	48 8b 52 20          	mov    0x20(%rdx),%rdx
  1e:	4c 89 c6             	mov    %r8,%rsi
  21:	48 c1 e6 05          	shl    $0x5,%rsi
  25:	4c 8d 4e 20          	lea    0x20(%rsi),%r9
  29:	49 83 f9 20          	cmp    $0x20,%r9
  2d:	bf 20 00 00 00       	mov    $0x20,%edi
  32:	49 0f 4c f9          	cmovl  %r9,%rdi
  36:	4d 85 c0             	test   %r8,%r8
  39:	0f 84 90 00 00 00    	je     cf <dot_general.67_kernel+0xcf>
  3f:	48 39 fe             	cmp    %rdi,%rsi
  42:	0f 83 7d 00 00 00    	jae    c5 <dot_general.67_kernel+0xc5>
  48:	48 81 c1 30 02 00 00 	add    $0x230,%rcx
  4f:	45 31 c0             	xor    %r8d,%r8d
  52:	c5 f9 57 c0          	vxorpd %xmm0,%xmm0,%xmm0
  56:	66 2e 0f 1f 84 00 00 	cs nopw 0x0(%rax,%rax,1)
  5d:	00 00 00 
  60:	4f 8d 0c 40          	lea    (%r8,%r8,2),%r9
  64:	c4 a2 7d 19 0c c8    	vbroadcastsd (%rax,%r9,8),%ymm1
  6a:	c4 a2 7d 19 54 c8 08 	vbroadcastsd 0x8(%rax,%r9,8),%ymm2
  71:	c4 a2 7d 19 5c c8 10 	vbroadcastsd 0x10(%rax,%r9,8),%ymm3
  78:	49 89 f1             	mov    %rsi,%r9
  7b:	0f 1f 44 00 00       	nopl   0x0(%rax,%rax,1)
  80:	c4 a1 7d 10 a4 c9 d0 	vmovupd -0x230(%rcx,%r9,8),%ymm4
  87:	fd ff ff 
  8a:	c4 e2 f5 a8 e0       	vfmadd213pd %ymm0,%ymm1,%ymm4
  8f:	c4 a2 ed b8 a4 c9 e8 	vfmadd231pd -0x118(%rcx,%r9,8),%ymm2,%ymm4
  96:	fe ff ff 
  99:	c4 a2 e5 b8 24 c9    	vfmadd231pd (%rcx,%r9,8),%ymm3,%ymm4
  9f:	c4 a1 7d 11 24 ca    	vmovupd %ymm4,(%rdx,%r9,8)
  a5:	49 83 c1 04          	add    $0x4,%r9
  a9:	49 39 f9             	cmp    %rdi,%r9
  ac:	72 d2                	jb     80 <dot_general.67_kernel+0x80>
  ae:	49 ff c0             	inc    %r8
  b1:	48 81 c2 18 01 00 00 	add    $0x118,%rdx
  b8:	48 81 c1 48 03 00 00 	add    $0x348,%rcx
  bf:	49 83 f8 20          	cmp    $0x20,%r8
  c3:	75 9b                	jne    60 <dot_general.67_kernel+0x60>
  c5:	31 c0                	xor    %eax,%eax
  c7:	5b                   	pop    %rbx
  c8:	41 5e                	pop    %r14
  ca:	5d                   	pop    %rbp
  cb:	c5 f8 77             	vzeroupper
  ce:	c3                   	ret
  cf:	48 39 fe             	cmp    %rdi,%rsi
  d2:	0f 83 ff 00 00 00    	jae    1d7 <dot_general.67_kernel+0x1d7>
  d8:	4c 8d 81 30 02 00 00 	lea    0x230(%rcx),%r8
  df:	45 31 c9             	xor    %r9d,%r9d
  e2:	c5 f9 57 c0          	vxorpd %xmm0,%xmm0,%xmm0
  e6:	eb 26                	jmp    10e <dot_general.67_kernel+0x10e>
  e8:	0f 1f 84 00 00 00 00 	nopl   0x0(%rax,%rax,1)
  ef:	00 
  f0:	49 ff c1             	inc    %r9
  f3:	48 81 c2 18 01 00 00 	add    $0x118,%rdx
  fa:	49 81 c0 48 03 00 00 	add    $0x348,%r8
 101:	48 81 c1 48 03 00 00 	add    $0x348,%rcx
 108:	49 83 f9 20          	cmp    $0x20,%r9
 10c:	74 b7                	je     c5 <dot_general.67_kernel+0xc5>
 10e:	4f 8d 1c 49          	lea    (%r9,%r9,2),%r11
 112:	4e 8d 14 d8          	lea    (%rax,%r11,8),%r10
 116:	c4 a2 7d 19 0c d8    	vbroadcastsd (%rax,%r11,8),%ymm1
 11c:	c4 a2 7d 19 54 d8 08 	vbroadcastsd 0x8(%rax,%r11,8),%ymm2
 123:	c4 a2 7d 19 5c d8 10 	vbroadcastsd 0x10(%rax,%r11,8),%ymm3
 12a:	49 89 f3             	mov    %rsi,%r11
 12d:	0f 1f 00             	nopl   (%rax)
 130:	c4 81 7d 10 a4 d8 d0 	vmovupd -0x230(%r8,%r11,8),%ymm4
 137:	fd ff ff 
 13a:	c4 e2 f5 a8 e0       	vfmadd213pd %ymm0,%ymm1,%ymm4
 13f:	c4 82 ed b8 a4 d8 e8 	vfmadd231pd -0x118(%r8,%r11,8),%ymm2,%ymm4
 146:	fe ff ff 
 149:	c4 82 e5 b8 24 d8    	vfmadd231pd (%r8,%r11,8),%ymm3,%ymm4
 14f:	c4 a1 7d 11 24 da    	vmovupd %ymm4,(%rdx,%r11,8)
 155:	49 83 c3 04          	add    $0x4,%r11
 159:	49 39 fb             	cmp    %rdi,%r11
 15c:	72 d2                	jb     130 <dot_general.67_kernel+0x130>
 15e:	49 89 cb             	mov    %rcx,%r11
 161:	31 db                	xor    %ebx,%ebx
 163:	eb 1f                	jmp    184 <dot_general.67_kernel+0x184>
 165:	66 66 2e 0f 1f 84 00 	data16 cs nopw 0x0(%rax,%rax,1)
 16c:	00 00 00 00 
 170:	48 ff c3             	inc    %rbx
 173:	49 81 c3 18 01 00 00 	add    $0x118,%r11
 17a:	48 83 fb 03          	cmp    $0x3,%rbx
 17e:	0f 84 6c ff ff ff    	je     f0 <dot_general.67_kernel+0xf0>
 184:	c4 c1 7b 10 0c da    	vmovsd (%r10,%rbx,8),%xmm1
 18a:	41 be 20 00 00 00    	mov    $0x20,%r14d
 190:	48 85 db             	test   %rbx,%rbx
 193:	74 2b                	je     1c0 <dot_general.67_kernel+0x1c0>
 195:	66 66 2e 0f 1f 84 00 	data16 cs nopw 0x0(%rax,%rax,1)
 19c:	00 00 00 00 
 1a0:	c4 81 7b 10 14 f3    	vmovsd (%r11,%r14,8),%xmm2
 1a6:	c4 a2 f1 a9 14 f2    	vfmadd213sd (%rdx,%r14,8),%xmm1,%xmm2
 1ac:	c4 a1 7b 11 14 f2    	vmovsd %xmm2,(%rdx,%r14,8)
 1b2:	49 ff c6             	inc    %r14
 1b5:	49 83 fe 23          	cmp    $0x23,%r14
 1b9:	75 e5                	jne    1a0 <dot_general.67_kernel+0x1a0>
 1bb:	eb b3                	jmp    170 <dot_general.67_kernel+0x170>
 1bd:	0f 1f 00             	nopl   (%rax)
 1c0:	c4 81 73 59 14 f3    	vmulsd (%r11,%r14,8),%xmm1,%xmm2
 1c6:	c4 a1 7b 11 14 f2    	vmovsd %xmm2,(%rdx,%r14,8)
 1cc:	49 ff c6             	inc    %r14
 1cf:	49 83 fe 23          	cmp    $0x23,%r14
 1d3:	75 eb                	jne    1c0 <dot_general.67_kernel+0x1c0>
 1d5:	eb 99                	jmp    170 <dot_general.67_kernel+0x170>
 1d7:	48 81 c2 00 01 00 00 	add    $0x100,%rdx
 1de:	48 81 c1 00 01 00 00 	add    $0x100,%rcx
 1e5:	31 f6                	xor    %esi,%esi
 1e7:	eb 22                	jmp    20b <dot_general.67_kernel+0x20b>
 1e9:	0f 1f 80 00 00 00 00 	nopl   0x0(%rax)
 1f0:	48 ff c6             	inc    %rsi
 1f3:	48 81 c2 18 01 00 00 	add    $0x118,%rdx
 1fa:	48 81 c1 48 03 00 00 	add    $0x348,%rcx
 201:	48 83 fe 20          	cmp    $0x20,%rsi
 205:	0f 84 ba fe ff ff    	je     c5 <dot_general.67_kernel+0xc5>
 20b:	48 8d 3c 76          	lea    (%rsi,%rsi,2),%rdi
 20f:	48 8d 3c f8          	lea    (%rax,%rdi,8),%rdi
 213:	49 89 c8             	mov    %rcx,%r8
 216:	45 31 c9             	xor    %r9d,%r9d
 219:	eb 15                	jmp    230 <dot_general.67_kernel+0x230>
 21b:	0f 1f 44 00 00       	nopl   0x0(%rax,%rax,1)
 220:	49 ff c1             	inc    %r9
 223:	49 81 c0 18 01 00 00 	add    $0x118,%r8
 22a:	49 83 f9 03          	cmp    $0x3,%r9
 22e:	74 c0                	je     1f0 <dot_general.67_kernel+0x1f0>
 230:	c4 a1 7b 10 04 cf    	vmovsd (%rdi,%r9,8),%xmm0
 236:	45 31 d2             	xor    %r10d,%r10d
 239:	4d 85 c9             	test   %r9,%r9
 23c:	74 22                	je     260 <dot_general.67_kernel+0x260>
 23e:	66 90                	xchg   %ax,%ax
 240:	c4 81 7b 10 0c d0    	vmovsd (%r8,%r10,8),%xmm1
 246:	c4 a2 f9 a9 0c d2    	vfmadd213sd (%rdx,%r10,8),%xmm0,%xmm1
 24c:	c4 a1 7b 11 0c d2    	vmovsd %xmm1,(%rdx,%r10,8)
 252:	49 ff c2             	inc    %r10
 255:	49 83 fa 03          	cmp    $0x3,%r10
 259:	75 e5                	jne    240 <dot_general.67_kernel+0x240>
 25b:	eb c3                	jmp    220 <dot_general.67_kernel+0x220>
 25d:	0f 1f 00             	nopl   (%rax)
 260:	c4 81 7b 59 0c d0    	vmulsd (%r8,%r10,8),%xmm0,%xmm1
 266:	c4 a1 7b 11 0c d2    	vmovsd %xmm1,(%rdx,%r10,8)
 26c:	49 ff c2             	inc    %r10
 26f:	49 83 fa 03          	cmp    $0x3,%r10
 273:	75 eb                	jne    260 <dot_general.67_kernel+0x260>
 275:	eb a9                	jmp    220 <dot_general.67_kernel+0x220>
