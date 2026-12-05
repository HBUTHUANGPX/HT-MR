
/home/ubuntu/HPX_LOCO_2/htmr-oracle/capsule-shape32-xla/module_0211.jit__lambda.obj-file.broadcast_multiply_fusion_kernel_module.o:     file format elf64-x86-64


Disassembly of section .ltext:

0000000000000000 <broadcast_multiply_fusion>:
   0:	55                   	push   %rbp
   1:	48 89 e5             	mov    %rsp,%rbp
   4:	48 8b 4f 18          	mov    0x18(%rdi),%rcx
   8:	48 8b 01             	mov    (%rcx),%rax
   b:	48 8b 49 10          	mov    0x10(%rcx),%rcx
   f:	c5 fb 10 00          	vmovsd (%rax),%xmm0
  13:	c5 fb 58 09          	vaddsd (%rcx),%xmm0,%xmm1
  17:	c5 fb 10 50 08       	vmovsd 0x8(%rax),%xmm2
  1c:	48 ba 00 00 00 00 00 	movabs $0x0,%rdx
  23:	00 00 00 
  26:	c5 fb 10 02          	vmovsd (%rdx),%xmm0
  2a:	c5 f3 59 c8          	vmulsd %xmm0,%xmm1,%xmm1
  2e:	c5 fb 11 08          	vmovsd %xmm1,(%rax)
  32:	c5 eb 58 49 08       	vaddsd 0x8(%rcx),%xmm2,%xmm1
  37:	c5 f3 59 c8          	vmulsd %xmm0,%xmm1,%xmm1
  3b:	c5 fb 11 48 08       	vmovsd %xmm1,0x8(%rax)
  40:	c5 fb 10 48 10       	vmovsd 0x10(%rax),%xmm1
  45:	c5 f3 58 49 10       	vaddsd 0x10(%rcx),%xmm1,%xmm1
  4a:	c5 f3 59 c8          	vmulsd %xmm0,%xmm1,%xmm1
  4e:	c5 fb 11 48 10       	vmovsd %xmm1,0x10(%rax)
  53:	c5 fb 10 48 18       	vmovsd 0x18(%rax),%xmm1
  58:	c5 f3 58 49 18       	vaddsd 0x18(%rcx),%xmm1,%xmm1
  5d:	c5 f3 59 c8          	vmulsd %xmm0,%xmm1,%xmm1
  61:	c5 fb 11 48 18       	vmovsd %xmm1,0x18(%rax)
  66:	c5 fb 10 48 20       	vmovsd 0x20(%rax),%xmm1
  6b:	c5 f3 58 49 20       	vaddsd 0x20(%rcx),%xmm1,%xmm1
  70:	c5 f3 59 c8          	vmulsd %xmm0,%xmm1,%xmm1
  74:	c5 fb 11 48 20       	vmovsd %xmm1,0x20(%rax)
  79:	c5 fb 10 48 28       	vmovsd 0x28(%rax),%xmm1
  7e:	c5 f3 58 49 28       	vaddsd 0x28(%rcx),%xmm1,%xmm1
  83:	c5 f3 59 c8          	vmulsd %xmm0,%xmm1,%xmm1
  87:	c5 fb 11 48 28       	vmovsd %xmm1,0x28(%rax)
  8c:	c5 fb 10 48 30       	vmovsd 0x30(%rax),%xmm1
  91:	c5 f3 58 49 30       	vaddsd 0x30(%rcx),%xmm1,%xmm1
  96:	c5 f3 59 c8          	vmulsd %xmm0,%xmm1,%xmm1
  9a:	c5 fb 11 48 30       	vmovsd %xmm1,0x30(%rax)
  9f:	c5 fb 10 48 38       	vmovsd 0x38(%rax),%xmm1
  a4:	c5 f3 58 49 38       	vaddsd 0x38(%rcx),%xmm1,%xmm1
  a9:	c5 f3 59 c8          	vmulsd %xmm0,%xmm1,%xmm1
  ad:	c5 fb 11 48 38       	vmovsd %xmm1,0x38(%rax)
  b2:	c5 fb 10 48 40       	vmovsd 0x40(%rax),%xmm1
  b7:	c5 f3 58 49 40       	vaddsd 0x40(%rcx),%xmm1,%xmm1
  bc:	c5 f3 59 c8          	vmulsd %xmm0,%xmm1,%xmm1
  c0:	c5 fb 11 48 40       	vmovsd %xmm1,0x40(%rax)
  c5:	c5 fb 10 48 48       	vmovsd 0x48(%rax),%xmm1
  ca:	c5 f3 58 49 48       	vaddsd 0x48(%rcx),%xmm1,%xmm1
  cf:	c5 f3 59 c8          	vmulsd %xmm0,%xmm1,%xmm1
  d3:	c5 fb 11 48 48       	vmovsd %xmm1,0x48(%rax)
  d8:	c5 fb 10 48 50       	vmovsd 0x50(%rax),%xmm1
  dd:	c5 f3 58 49 50       	vaddsd 0x50(%rcx),%xmm1,%xmm1
  e2:	c5 f3 59 c8          	vmulsd %xmm0,%xmm1,%xmm1
  e6:	c5 fb 11 48 50       	vmovsd %xmm1,0x50(%rax)
  eb:	c5 fb 10 48 58       	vmovsd 0x58(%rax),%xmm1
  f0:	c5 f3 58 49 58       	vaddsd 0x58(%rcx),%xmm1,%xmm1
  f5:	c5 f3 59 c8          	vmulsd %xmm0,%xmm1,%xmm1
  f9:	c5 fb 11 48 58       	vmovsd %xmm1,0x58(%rax)
  fe:	c5 fb 10 48 60       	vmovsd 0x60(%rax),%xmm1
 103:	c5 f3 58 49 60       	vaddsd 0x60(%rcx),%xmm1,%xmm1
 108:	c5 f3 59 c8          	vmulsd %xmm0,%xmm1,%xmm1
 10c:	c5 fb 11 48 60       	vmovsd %xmm1,0x60(%rax)
 111:	c5 fb 10 48 68       	vmovsd 0x68(%rax),%xmm1
 116:	c5 f3 58 49 68       	vaddsd 0x68(%rcx),%xmm1,%xmm1
 11b:	c5 f3 59 c8          	vmulsd %xmm0,%xmm1,%xmm1
 11f:	c5 fb 11 48 68       	vmovsd %xmm1,0x68(%rax)
 124:	c5 fb 10 48 70       	vmovsd 0x70(%rax),%xmm1
 129:	c5 f3 58 49 70       	vaddsd 0x70(%rcx),%xmm1,%xmm1
 12e:	c5 f3 59 c8          	vmulsd %xmm0,%xmm1,%xmm1
 132:	c5 fb 11 48 70       	vmovsd %xmm1,0x70(%rax)
 137:	c5 fb 10 48 78       	vmovsd 0x78(%rax),%xmm1
 13c:	c5 f3 58 49 78       	vaddsd 0x78(%rcx),%xmm1,%xmm1
 141:	c5 f3 59 c8          	vmulsd %xmm0,%xmm1,%xmm1
 145:	c5 fb 11 48 78       	vmovsd %xmm1,0x78(%rax)
 14a:	c5 fb 10 88 80 00 00 	vmovsd 0x80(%rax),%xmm1
 151:	00 
 152:	c5 f3 58 89 80 00 00 	vaddsd 0x80(%rcx),%xmm1,%xmm1
 159:	00 
 15a:	c5 f3 59 c8          	vmulsd %xmm0,%xmm1,%xmm1
 15e:	c5 fb 11 88 80 00 00 	vmovsd %xmm1,0x80(%rax)
 165:	00 
 166:	c5 fb 10 88 88 00 00 	vmovsd 0x88(%rax),%xmm1
 16d:	00 
 16e:	c5 f3 58 89 88 00 00 	vaddsd 0x88(%rcx),%xmm1,%xmm1
 175:	00 
 176:	c5 f3 59 c8          	vmulsd %xmm0,%xmm1,%xmm1
 17a:	c5 fb 11 88 88 00 00 	vmovsd %xmm1,0x88(%rax)
 181:	00 
 182:	c5 fb 10 88 90 00 00 	vmovsd 0x90(%rax),%xmm1
 189:	00 
 18a:	c5 f3 58 89 90 00 00 	vaddsd 0x90(%rcx),%xmm1,%xmm1
 191:	00 
 192:	c5 f3 59 c8          	vmulsd %xmm0,%xmm1,%xmm1
 196:	c5 fb 11 88 90 00 00 	vmovsd %xmm1,0x90(%rax)
 19d:	00 
 19e:	c5 fb 10 88 98 00 00 	vmovsd 0x98(%rax),%xmm1
 1a5:	00 
 1a6:	c5 f3 58 89 98 00 00 	vaddsd 0x98(%rcx),%xmm1,%xmm1
 1ad:	00 
 1ae:	c5 f3 59 c8          	vmulsd %xmm0,%xmm1,%xmm1
 1b2:	c5 fb 11 88 98 00 00 	vmovsd %xmm1,0x98(%rax)
 1b9:	00 
 1ba:	c5 fb 10 88 a0 00 00 	vmovsd 0xa0(%rax),%xmm1
 1c1:	00 
 1c2:	c5 f3 58 89 a0 00 00 	vaddsd 0xa0(%rcx),%xmm1,%xmm1
 1c9:	00 
 1ca:	c5 f3 59 c8          	vmulsd %xmm0,%xmm1,%xmm1
 1ce:	c5 fb 11 88 a0 00 00 	vmovsd %xmm1,0xa0(%rax)
 1d5:	00 
 1d6:	c5 fb 10 88 a8 00 00 	vmovsd 0xa8(%rax),%xmm1
 1dd:	00 
 1de:	c5 f3 58 89 a8 00 00 	vaddsd 0xa8(%rcx),%xmm1,%xmm1
 1e5:	00 
 1e6:	c5 f3 59 c8          	vmulsd %xmm0,%xmm1,%xmm1
 1ea:	c5 fb 11 88 a8 00 00 	vmovsd %xmm1,0xa8(%rax)
 1f1:	00 
 1f2:	c5 fb 10 88 b0 00 00 	vmovsd 0xb0(%rax),%xmm1
 1f9:	00 
 1fa:	c5 f3 58 89 b0 00 00 	vaddsd 0xb0(%rcx),%xmm1,%xmm1
 201:	00 
 202:	c5 f3 59 c8          	vmulsd %xmm0,%xmm1,%xmm1
 206:	c5 fb 11 88 b0 00 00 	vmovsd %xmm1,0xb0(%rax)
 20d:	00 
 20e:	c5 fb 10 88 b8 00 00 	vmovsd 0xb8(%rax),%xmm1
 215:	00 
 216:	c5 f3 58 89 b8 00 00 	vaddsd 0xb8(%rcx),%xmm1,%xmm1
 21d:	00 
 21e:	c5 f3 59 c8          	vmulsd %xmm0,%xmm1,%xmm1
 222:	c5 fb 11 88 b8 00 00 	vmovsd %xmm1,0xb8(%rax)
 229:	00 
 22a:	c5 fb 10 88 c0 00 00 	vmovsd 0xc0(%rax),%xmm1
 231:	00 
 232:	c5 f3 58 89 c0 00 00 	vaddsd 0xc0(%rcx),%xmm1,%xmm1
 239:	00 
 23a:	c5 f3 59 c8          	vmulsd %xmm0,%xmm1,%xmm1
 23e:	c5 fb 11 88 c0 00 00 	vmovsd %xmm1,0xc0(%rax)
 245:	00 
 246:	c5 fb 10 88 c8 00 00 	vmovsd 0xc8(%rax),%xmm1
 24d:	00 
 24e:	c5 f3 58 89 c8 00 00 	vaddsd 0xc8(%rcx),%xmm1,%xmm1
 255:	00 
 256:	c5 f3 59 c8          	vmulsd %xmm0,%xmm1,%xmm1
 25a:	c5 fb 11 88 c8 00 00 	vmovsd %xmm1,0xc8(%rax)
 261:	00 
 262:	c5 fb 10 88 d0 00 00 	vmovsd 0xd0(%rax),%xmm1
 269:	00 
 26a:	c5 f3 58 89 d0 00 00 	vaddsd 0xd0(%rcx),%xmm1,%xmm1
 271:	00 
 272:	c5 f3 59 c8          	vmulsd %xmm0,%xmm1,%xmm1
 276:	c5 fb 11 88 d0 00 00 	vmovsd %xmm1,0xd0(%rax)
 27d:	00 
 27e:	c5 fb 10 88 d8 00 00 	vmovsd 0xd8(%rax),%xmm1
 285:	00 
 286:	c5 f3 58 89 d8 00 00 	vaddsd 0xd8(%rcx),%xmm1,%xmm1
 28d:	00 
 28e:	c5 f3 59 c8          	vmulsd %xmm0,%xmm1,%xmm1
 292:	c5 fb 11 88 d8 00 00 	vmovsd %xmm1,0xd8(%rax)
 299:	00 
 29a:	c5 fb 10 88 e0 00 00 	vmovsd 0xe0(%rax),%xmm1
 2a1:	00 
 2a2:	c5 f3 58 89 e0 00 00 	vaddsd 0xe0(%rcx),%xmm1,%xmm1
 2a9:	00 
 2aa:	c5 f3 59 c8          	vmulsd %xmm0,%xmm1,%xmm1
 2ae:	c5 fb 11 88 e0 00 00 	vmovsd %xmm1,0xe0(%rax)
 2b5:	00 
 2b6:	c5 fb 10 88 e8 00 00 	vmovsd 0xe8(%rax),%xmm1
 2bd:	00 
 2be:	c5 f3 58 89 e8 00 00 	vaddsd 0xe8(%rcx),%xmm1,%xmm1
 2c5:	00 
 2c6:	c5 f3 59 c8          	vmulsd %xmm0,%xmm1,%xmm1
 2ca:	c5 fb 11 88 e8 00 00 	vmovsd %xmm1,0xe8(%rax)
 2d1:	00 
 2d2:	c5 fb 10 88 f0 00 00 	vmovsd 0xf0(%rax),%xmm1
 2d9:	00 
 2da:	c5 f3 58 89 f0 00 00 	vaddsd 0xf0(%rcx),%xmm1,%xmm1
 2e1:	00 
 2e2:	c5 f3 59 c8          	vmulsd %xmm0,%xmm1,%xmm1
 2e6:	c5 fb 11 88 f0 00 00 	vmovsd %xmm1,0xf0(%rax)
 2ed:	00 
 2ee:	c5 fb 10 88 f8 00 00 	vmovsd 0xf8(%rax),%xmm1
 2f5:	00 
 2f6:	c5 f3 58 89 f8 00 00 	vaddsd 0xf8(%rcx),%xmm1,%xmm1
 2fd:	00 
 2fe:	c5 f3 59 c0          	vmulsd %xmm0,%xmm1,%xmm0
 302:	c5 fb 11 80 f8 00 00 	vmovsd %xmm0,0xf8(%rax)
 309:	00 
 30a:	31 c0                	xor    %eax,%eax
 30c:	5d                   	pop    %rbp
 30d:	c3                   	ret
