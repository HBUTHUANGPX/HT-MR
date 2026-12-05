
/home/ubuntu/HPX_LOCO_2/htmr-oracle/capsule-shape1-xla/module_0211.jit__lambda.obj-file.part_00.o:     file format elf64-x86-64


Disassembly of section .ltext:

0000000000000000 <bitcast_dot_fusion>:
   0:	55                   	push   %rbp
   1:	48 89 e5             	mov    %rsp,%rbp
   4:	41 57                	push   %r15
   6:	41 56                	push   %r14
   8:	41 55                	push   %r13
   a:	41 54                	push   %r12
   c:	53                   	push   %rbx
   d:	48 8b 7f 18          	mov    0x18(%rdi),%rdi
  11:	48 8b 47 20          	mov    0x20(%rdi),%rax
  15:	48 8b 5f 30          	mov    0x30(%rdi),%rbx
  19:	48 8b 8f f0 00 00 00 	mov    0xf0(%rdi),%rcx
  20:	48 8b 97 00 01 00 00 	mov    0x100(%rdi),%rdx
  27:	48 8b b7 10 01 00 00 	mov    0x110(%rdi),%rsi
  2e:	4c 8d bb f0 0a 00 00 	lea    0xaf0(%rbx),%r15
  35:	4c 8d 92 98 02 00 00 	lea    0x298(%rdx),%r10
  3c:	4c 8d 49 78          	lea    0x78(%rcx),%r9
  40:	4c 8d 86 18 01 00 00 	lea    0x118(%rsi),%r8
  47:	48 89 9d 70 ff ff ff 	mov    %rbx,-0x90(%rbp)
  4e:	4c 8d 9b 58 1b 00 00 	lea    0x1b58(%rbx),%r11
  55:	48 8d 58 23          	lea    0x23(%rax),%rbx
  59:	4c 8d b2 e0 0b 00 00 	lea    0xbe0(%rdx),%r14
  60:	4c 39 de             	cmp    %r11,%rsi
  63:	0f 92 45 b9          	setb   -0x47(%rbp)
  67:	4c 89 7d 98          	mov    %r15,-0x68(%rbp)
  6b:	4d 39 c7             	cmp    %r8,%r15
  6e:	0f 92 45 ba          	setb   -0x46(%rbp)
  72:	48 39 de             	cmp    %rbx,%rsi
  75:	0f 92 45 bb          	setb   -0x45(%rbp)
  79:	4c 39 c0             	cmp    %r8,%rax
  7c:	0f 92 45 bc          	setb   -0x44(%rbp)
  80:	4c 39 f6             	cmp    %r14,%rsi
  83:	0f 92 45 bd          	setb   -0x43(%rbp)
  87:	4d 39 c2             	cmp    %r8,%r10
  8a:	0f 92 45 be          	setb   -0x42(%rbp)
  8e:	4c 8d 91 40 02 00 00 	lea    0x240(%rcx),%r10
  95:	4c 39 d6             	cmp    %r10,%rsi
  98:	0f 92 45 bf          	setb   -0x41(%rbp)
  9c:	4d 39 c1             	cmp    %r8,%r9
  9f:	4c 8b bf e0 00 00 00 	mov    0xe0(%rdi),%r15
  a6:	0f 92 45 c0          	setb   -0x40(%rbp)
  aa:	4d 8d 4f 08          	lea    0x8(%r15),%r9
  ae:	4c 39 ce             	cmp    %r9,%rsi
  b1:	0f 92 45 c1          	setb   -0x3f(%rbp)
  b5:	4d 39 c7             	cmp    %r8,%r15
  b8:	0f 92 45 c2          	setb   -0x3e(%rbp)
  bc:	4c 8b a7 90 00 00 00 	mov    0x90(%rdi),%r12
  c3:	4d 8d 4c 24 08       	lea    0x8(%r12),%r9
  c8:	4c 39 ce             	cmp    %r9,%rsi
  cb:	4c 8b 4f 50          	mov    0x50(%rdi),%r9
  cf:	c4 c1 7b 10 01       	vmovsd (%r9),%xmm0
  d4:	c4 c1 7b 10 49 08    	vmovsd 0x8(%r9),%xmm1
  da:	0f 92 45 c3          	setb   -0x3d(%rbp)
  de:	c4 c1 7b 10 51 10    	vmovsd 0x10(%r9),%xmm2
  e4:	4d 39 c4             	cmp    %r8,%r12
  e7:	0f 92 45 c4          	setb   -0x3c(%rbp)
  eb:	4c 8b 8f 80 00 00 00 	mov    0x80(%rdi),%r9
  f2:	4d 8d 51 18          	lea    0x18(%r9),%r10
  f6:	4c 39 d6             	cmp    %r10,%rsi
  f9:	0f 92 45 c5          	setb   -0x3b(%rbp)
  fd:	4d 39 c1             	cmp    %r8,%r9
 100:	0f 92 45 c6          	setb   -0x3a(%rbp)
 104:	4c 8b 17             	mov    (%rdi),%r10
 107:	4d 8d 9a 60 0c 00 00 	lea    0xc60(%r10),%r11
 10e:	4c 39 de             	cmp    %r11,%rsi
 111:	0f 92 45 c7          	setb   -0x39(%rbp)
 115:	4d 8d 9a 18 05 00 00 	lea    0x518(%r10),%r11
 11c:	4d 39 c3             	cmp    %r8,%r11
 11f:	0f 92 45 c8          	setb   -0x38(%rbp)
 123:	48 8b 9f d0 00 00 00 	mov    0xd0(%rdi),%rbx
 12a:	4c 8d 5b 08          	lea    0x8(%rbx),%r11
 12e:	4c 39 de             	cmp    %r11,%rsi
 131:	0f 92 45 c9          	setb   -0x37(%rbp)
 135:	48 89 9d 78 ff ff ff 	mov    %rbx,-0x88(%rbp)
 13c:	4c 39 c3             	cmp    %r8,%rbx
 13f:	48 8b 5f 70          	mov    0x70(%rdi),%rbx
 143:	0f 92 45 ca          	setb   -0x36(%rbp)
 147:	4c 8d 5b 08          	lea    0x8(%rbx),%r11
 14b:	4c 39 de             	cmp    %r11,%rsi
 14e:	0f 92 45 cb          	setb   -0x35(%rbp)
 152:	48 89 5d a0          	mov    %rbx,-0x60(%rbp)
 156:	4c 39 c3             	cmp    %r8,%rbx
 159:	48 8b 9f c0 00 00 00 	mov    0xc0(%rdi),%rbx
 160:	4c 8d 5b 08          	lea    0x8(%rbx),%r11
 164:	0f 92 45 cc          	setb   -0x34(%rbp)
 168:	4c 39 de             	cmp    %r11,%rsi
 16b:	0f 92 45 cd          	setb   -0x33(%rbp)
 16f:	48 89 5d 80          	mov    %rbx,-0x80(%rbp)
 173:	4c 39 c3             	cmp    %r8,%rbx
 176:	48 8b 9f b0 00 00 00 	mov    0xb0(%rdi),%rbx
 17d:	4c 8d 5b 08          	lea    0x8(%rbx),%r11
 181:	0f 92 45 ce          	setb   -0x32(%rbp)
 185:	4c 39 de             	cmp    %r11,%rsi
 188:	0f 92 45 cf          	setb   -0x31(%rbp)
 18c:	48 89 5d 88          	mov    %rbx,-0x78(%rbp)
 190:	4c 39 c3             	cmp    %r8,%rbx
 193:	48 8b 9f a0 00 00 00 	mov    0xa0(%rdi),%rbx
 19a:	0f 92 45 d0          	setb   -0x30(%rbp)
 19e:	4c 8d 5b 08          	lea    0x8(%rbx),%r11
 1a2:	4c 39 de             	cmp    %r11,%rsi
 1a5:	0f 92 45 d1          	setb   -0x2f(%rbp)
 1a9:	48 89 5d a8          	mov    %rbx,-0x58(%rbp)
 1ad:	4c 39 c3             	cmp    %r8,%rbx
 1b0:	4c 8b 6f 60          	mov    0x60(%rdi),%r13
 1b4:	49 8d 5d 18          	lea    0x18(%r13),%rbx
 1b8:	0f 92 45 d2          	setb   -0x2e(%rbp)
 1bc:	48 39 de             	cmp    %rbx,%rsi
 1bf:	0f 92 45 d3          	setb   -0x2d(%rbp)
 1c3:	4d 39 c5             	cmp    %r8,%r13
 1c6:	4c 8b 5f 40          	mov    0x40(%rdi),%r11
 1ca:	49 8d 9b e8 67 00 00 	lea    0x67e8(%r11),%rbx
 1d1:	0f 92 45 d4          	setb   -0x2c(%rbp)
 1d5:	48 39 de             	cmp    %rbx,%rsi
 1d8:	4c 8b 77 10          	mov    0x10(%rdi),%r14
 1dc:	4c 89 5d b0          	mov    %r11,-0x50(%rbp)
 1e0:	49 8d bb f0 0a 00 00 	lea    0xaf0(%r11),%rdi
 1e7:	0f 92 45 d5          	setb   -0x2b(%rbp)
 1eb:	4c 39 c7             	cmp    %r8,%rdi
 1ee:	49 8d 9e 48 03 00 00 	lea    0x348(%r14),%rbx
 1f5:	0f 92 45 d6          	setb   -0x2a(%rbp)
 1f9:	48 39 de             	cmp    %rbx,%rsi
 1fc:	0f 92 45 d7          	setb   -0x29(%rbp)
 200:	4c 89 75 90          	mov    %r14,-0x70(%rbp)
 204:	4d 39 c6             	cmp    %r8,%r14
 207:	41 0f 92 c0          	setb   %r8b
 20b:	31 db                	xor    %ebx,%ebx
 20d:	44 0f b6 5d ba       	movzbl -0x46(%rbp),%r11d
 212:	44 84 5d b9          	test   %r11b,-0x47(%rbp)
 216:	0f 85 f7 04 00 00    	jne    713 <bitcast_dot_fusion+0x713>
 21c:	44 0f b6 5d bc       	movzbl -0x44(%rbp),%r11d
 221:	44 20 5d bb          	and    %r11b,-0x45(%rbp)
 225:	0f 85 e8 04 00 00    	jne    713 <bitcast_dot_fusion+0x713>
 22b:	44 0f b6 5d be       	movzbl -0x42(%rbp),%r11d
 230:	44 20 5d bd          	and    %r11b,-0x43(%rbp)
 234:	0f 85 d9 04 00 00    	jne    713 <bitcast_dot_fusion+0x713>
 23a:	44 0f b6 5d c0       	movzbl -0x40(%rbp),%r11d
 23f:	44 20 5d bf          	and    %r11b,-0x41(%rbp)
 243:	0f 85 ca 04 00 00    	jne    713 <bitcast_dot_fusion+0x713>
 249:	44 0f b6 5d c2       	movzbl -0x3e(%rbp),%r11d
 24e:	44 20 5d c1          	and    %r11b,-0x3f(%rbp)
 252:	0f 85 bb 04 00 00    	jne    713 <bitcast_dot_fusion+0x713>
 258:	44 0f b6 5d c4       	movzbl -0x3c(%rbp),%r11d
 25d:	44 20 5d c3          	and    %r11b,-0x3d(%rbp)
 261:	0f 85 ac 04 00 00    	jne    713 <bitcast_dot_fusion+0x713>
 267:	44 0f b6 5d c6       	movzbl -0x3a(%rbp),%r11d
 26c:	44 20 5d c5          	and    %r11b,-0x3b(%rbp)
 270:	0f 85 9d 04 00 00    	jne    713 <bitcast_dot_fusion+0x713>
 276:	44 0f b6 5d c8       	movzbl -0x38(%rbp),%r11d
 27b:	44 20 5d c7          	and    %r11b,-0x39(%rbp)
 27f:	0f 85 8e 04 00 00    	jne    713 <bitcast_dot_fusion+0x713>
 285:	44 0f b6 5d ca       	movzbl -0x36(%rbp),%r11d
 28a:	44 20 5d c9          	and    %r11b,-0x37(%rbp)
 28e:	0f 85 7f 04 00 00    	jne    713 <bitcast_dot_fusion+0x713>
 294:	44 0f b6 5d cc       	movzbl -0x34(%rbp),%r11d
 299:	44 20 5d cb          	and    %r11b,-0x35(%rbp)
 29d:	0f 85 70 04 00 00    	jne    713 <bitcast_dot_fusion+0x713>
 2a3:	44 0f b6 5d ce       	movzbl -0x32(%rbp),%r11d
 2a8:	44 20 5d cd          	and    %r11b,-0x33(%rbp)
 2ac:	0f 85 61 04 00 00    	jne    713 <bitcast_dot_fusion+0x713>
 2b2:	44 0f b6 5d d0       	movzbl -0x30(%rbp),%r11d
 2b7:	44 20 5d cf          	and    %r11b,-0x31(%rbp)
 2bb:	0f 85 52 04 00 00    	jne    713 <bitcast_dot_fusion+0x713>
 2c1:	44 0f b6 5d d2       	movzbl -0x2e(%rbp),%r11d
 2c6:	44 20 5d d1          	and    %r11b,-0x2f(%rbp)
 2ca:	0f 85 43 04 00 00    	jne    713 <bitcast_dot_fusion+0x713>
 2d0:	44 0f b6 5d d4       	movzbl -0x2c(%rbp),%r11d
 2d5:	44 20 5d d3          	and    %r11b,-0x2d(%rbp)
 2d9:	0f 85 34 04 00 00    	jne    713 <bitcast_dot_fusion+0x713>
 2df:	44 0f b6 5d d6       	movzbl -0x2a(%rbp),%r11d
 2e4:	44 20 5d d5          	and    %r11b,-0x2b(%rbp)
 2e8:	0f 85 25 04 00 00    	jne    713 <bitcast_dot_fusion+0x713>
 2ee:	44 20 45 d7          	and    %r8b,-0x29(%rbp)
 2f2:	0f 85 1b 04 00 00    	jne    713 <bitcast_dot_fusion+0x713>
 2f8:	4c 8b 45 80          	mov    -0x80(%rbp),%r8
 2fc:	c4 41 7b 10 08       	vmovsd (%r8),%xmm9
 301:	c5 7b 10 9a b8 02 00 	vmovsd 0x2b8(%rdx),%xmm11
 308:	00 
 309:	c4 c2 7d 19 2c 24    	vbroadcastsd (%r12),%ymm5
 30f:	c4 41 7b 10 27       	vmovsd (%r15),%xmm12
 314:	c5 fb 10 9a b8 0b 00 	vmovsd 0xbb8(%rdx),%xmm3
 31b:	00 
 31c:	c5 e3 58 99 30 02 00 	vaddsd 0x230(%rcx),%xmm3,%xmm3
 323:	00 
 324:	c4 e2 7d 19 db       	vbroadcastsd %xmm3,%ymm3
 329:	49 b8 00 00 00 00 00 	movabs $0x0,%r8
 330:	00 00 00 
 333:	c4 41 7b 10 10       	vmovsd (%r8),%xmm10
 338:	62 d1 af 08 c2 c4 01 	vcmpltsd %xmm12,%xmm10,%k0
 33f:	62 f2 7e 08 38 e0    	vpmovm2d %k0,%xmm4
 345:	c4 e2 79 58 e4       	vpbroadcastd %xmm4,%xmm4
 34a:	62 f2 7e 08 39 cc    	vpmovd2m %xmm4,%k1
 350:	c4 41 39 57 c0       	vxorpd %xmm8,%xmm8,%xmm8
 355:	c4 c1 55 5f e0       	vmaxpd %ymm8,%ymm5,%ymm4
 35a:	62 f1 d5 28 c2 d5 03 	vcmpunordpd %ymm5,%ymm5,%k2
 361:	62 f1 fd 2a 28 e5    	vmovapd %ymm5,%ymm4{%k2}
 367:	49 bb 00 00 00 00 00 	movabs $0x0,%r11
 36e:	00 00 00 
 371:	c4 c2 7d 19 33       	vbroadcastsd (%r11),%ymm6
 376:	62 f1 cd a9 5d fc    	vminpd %ymm4,%ymm6,%ymm7{%k1}{z}
 37c:	62 d2 c5 38 b8 59 01 	vfmadd231pd 0x8(%r9){1to4},%ymm7,%ymm3
 383:	c5 fb 10 a2 98 0b 00 	vmovsd 0xb98(%rdx),%xmm4
 38a:	00 
 38b:	62 d1 e5 38 5c 9a 38 	vsubpd 0xc38(%r10){1to4},%ymm3,%ymm3
 392:	0c 00 00 
 395:	c5 db 58 a1 28 02 00 	vaddsd 0x228(%rcx),%xmm4,%xmm4
 39c:	00 
 39d:	c4 e2 7d 19 e4       	vbroadcastsd %xmm4,%ymm4
 3a2:	62 d2 c5 38 b8 21    	vfmadd231pd (%r9){1to4},%ymm7,%ymm4
 3a8:	62 d1 dd 38 5c a2 18 	vsubpd 0xc18(%r10){1to4},%ymm4,%ymm4
 3af:	0c 00 00 
 3b2:	c5 23 58 b9 80 00 00 	vaddsd 0x80(%rcx),%xmm11,%xmm15
 3b9:	00 
 3ba:	4c 8b 85 78 ff ff ff 	mov    -0x88(%rbp),%r8
 3c1:	62 c1 ff 08 10 08    	vmovsd (%r8),%xmm17
 3c7:	c4 41 11 57 ed       	vxorpd %xmm13,%xmm13,%xmm13
 3cc:	c4 41 7b 10 1b       	vmovsd (%r11),%xmm11
 3d1:	c4 41 33 59 c9       	vmulsd %xmm9,%xmm9,%xmm9
 3d6:	62 52 f5 00 bb cc    	vfmsub231sd %xmm12,%xmm17,%xmm9
 3dc:	c4 41 79 2e ca       	vucomisd %xmm10,%xmm9
 3e1:	77 08                	ja     3eb <bitcast_dot_fusion+0x3eb>
 3e3:	62 a1 fd 00 57 c0    	vxorpd %xmm16,%xmm16,%xmm16
 3e9:	eb 26                	jmp    411 <bitcast_dot_fusion+0x411>
 3eb:	4c 8b 45 88          	mov    -0x78(%rbp),%r8
 3ef:	c4 41 7b 10 08       	vmovsd (%r8),%xmm9
 3f4:	c4 41 33 5f e5       	vmaxsd %xmm13,%xmm9,%xmm12
 3f9:	62 d1 b7 08 c2 d1 03 	vcmpunordsd %xmm9,%xmm9,%k2
 400:	62 51 9f 0a 10 e1    	vmovsd %xmm9,%xmm12,%xmm12{%k2}
 406:	c4 41 23 5d cc       	vminsd %xmm12,%xmm11,%xmm9
 40b:	62 c2 fd 28 19 c1    	vbroadcastsd %xmm9,%ymm16
 411:	4c 8b 45 a0          	mov    -0x60(%rbp),%r8
 415:	4c 8b 5d a8          	mov    -0x58(%rbp),%r11
 419:	4c 8b 75 98          	mov    -0x68(%rbp),%r14
 41d:	c5 7b 10 8a d8 02 00 	vmovsd 0x2d8(%rdx),%xmm9
 424:	00 
 425:	c5 7b 10 a2 d8 0b 00 	vmovsd 0xbd8(%rdx),%xmm12
 42c:	00 
 42d:	c5 7b 10 b2 98 02 00 	vmovsd 0x298(%rdx),%xmm14
 434:	00 
 435:	c4 42 7d 19 ff       	vbroadcastsd %xmm15,%ymm15
 43a:	62 c1 fd 08 2e ca    	vucomisd %xmm10,%xmm17
 440:	76 6e                	jbe    4b0 <bitcast_dot_fusion+0x4b0>
 442:	62 f1 fd a9 28 ed    	vmovapd %ymm5,%ymm5{%k1}{z}
 448:	c4 41 7b 10 10       	vmovsd (%r8),%xmm10
 44d:	c4 41 55 5f c0       	vmaxpd %ymm8,%ymm5,%ymm8
 452:	62 f1 d5 28 c2 d5 03 	vcmpunordpd %ymm5,%ymm5,%k2
 459:	62 71 fd 2a 28 c5    	vmovapd %ymm5,%ymm8{%k2}
 45f:	62 c1 af 08 5f cd    	vmaxsd %xmm13,%xmm10,%xmm17
 465:	62 d1 af 08 c2 d2 03 	vcmpunordsd %xmm10,%xmm10,%k2
 46c:	c4 c1 4d 5d f0       	vminpd %ymm8,%ymm6,%ymm6
 471:	62 c1 f7 02 10 ca    	vmovsd %xmm10,%xmm17,%xmm17{%k2}
 477:	c4 41 7b 10 03       	vmovsd (%r11),%xmm8
 47c:	62 f1 d5 28 c2 d6 04 	vcmpneqpd %ymm6,%ymm5,%k2
 483:	62 b1 a7 08 5d e9    	vminsd %xmm17,%xmm11,%xmm5
 489:	c4 c1 3b 5f f5       	vmaxsd %xmm13,%xmm8,%xmm6
 48e:	62 d1 bf 08 c2 d8 03 	vcmpunordsd %xmm8,%xmm8,%k3
 495:	62 d1 cf 0b 10 f0    	vmovsd %xmm8,%xmm6,%xmm6{%k3}
 49b:	c5 a3 5d f6          	vminsd %xmm6,%xmm11,%xmm6
 49f:	c4 62 7d 19 c6       	vbroadcastsd %xmm6,%ymm8
 4a4:	62 31 fd 29 28 c0    	vmovapd %ymm16,%ymm8{%k1}
 4aa:	62 72 fd 2a 19 c5    	vbroadcastsd %xmm5,%ymm8{%k2}
 4b0:	62 52 bd 38 b8 7d 01 	vfmadd231pd 0x8(%r13){1to4},%ymm8,%ymm15
 4b7:	62 d1 85 38 5c aa 38 	vsubpd 0x538(%r10){1to4},%ymm15,%ymm5
 4be:	05 00 00 
 4c1:	c5 8b 58 71 78       	vaddsd 0x78(%rcx),%xmm14,%xmm6
 4c6:	c4 e2 7d 19 f6       	vbroadcastsd %xmm6,%ymm6
 4cb:	62 d2 bd 38 b8 75 00 	vfmadd231pd 0x0(%r13){1to4},%ymm8,%ymm6
 4d2:	62 d1 cd 38 5c b2 18 	vsubpd 0x518(%r10){1to4},%ymm6,%ymm6
 4d9:	05 00 00 
 4dc:	c5 1b 58 91 38 02 00 	vaddsd 0x238(%rcx),%xmm12,%xmm10
 4e3:	00 
 4e4:	c4 42 7d 19 d2       	vbroadcastsd %xmm10,%ymm10
 4e9:	62 d2 ad 38 98 79 02 	vfmadd132pd 0x10(%r9){1to4},%ymm10,%ymm7
 4f0:	62 d1 c5 38 5c ba 58 	vsubpd 0xc58(%r10){1to4},%ymm7,%ymm7
 4f7:	0c 00 00 
 4fa:	c5 33 58 89 88 00 00 	vaddsd 0x88(%rcx),%xmm9,%xmm9
 501:	00 
 502:	c4 42 7d 19 c9       	vbroadcastsd %xmm9,%ymm9
 507:	62 52 bd 38 b8 4d 02 	vfmadd231pd 0x10(%r13){1to4},%ymm8,%ymm9
 50e:	62 51 b5 38 5c 82 58 	vsubpd 0x558(%r10){1to4},%ymm9,%ymm8
 515:	05 00 00 
 518:	c4 62 7d 19 c8       	vbroadcastsd %xmm0,%ymm9
 51d:	c4 62 7d 19 d1       	vbroadcastsd %xmm1,%ymm10
 522:	c4 62 7d 19 da       	vbroadcastsd %xmm2,%ymm11
 527:	4c 8b 45 90          	mov    -0x70(%rbp),%r8
 52b:	49 83 c0 10          	add    $0x10,%r8
 52f:	45 31 db             	xor    %r11d,%r11d
 532:	48 bb 00 00 00 00 00 	movabs $0x0,%rbx
 539:	00 00 00 
 53c:	c5 7d 28 23          	vmovapd (%rbx),%ymm12
 540:	48 bb 00 00 00 00 00 	movabs $0x0,%rbx
 547:	00 00 00 
 54a:	c5 7d 28 2b          	vmovapd (%rbx),%ymm13
 54e:	48 bb 00 00 00 00 00 	movabs $0x0,%rbx
 555:	00 00 00 
 558:	c5 7d 28 33          	vmovapd (%rbx),%ymm14
 55c:	c4 41 01 57 ff       	vxorpd %xmm15,%xmm15,%xmm15
 561:	48 bb 00 00 00 00 00 	movabs $0x0,%rbx
 568:	00 00 00 
 56b:	62 e1 fd 28 28 03    	vmovapd (%rbx),%ymm16
 571:	66 66 66 66 66 66 2e 	data16 data16 data16 data16 data16 cs nopw 0x0(%rax,%rax,1)
 578:	0f 1f 84 00 00 00 00 
 57f:	00 
 580:	62 81 fd 28 28 8c de 	vmovapd 0xf50(%r14,%r11,8),%ymm17
 587:	50 0f 00 00 
 58b:	62 a1 7d 08 6e 14 18 	vmovd  (%rax,%r11,1),%xmm18
 592:	62 b1 6d 00 71 f2 07 	vpsllw $0x7,%xmm18,%xmm18
 599:	62 b2 7e 08 29 ca    	vpmovb2m %xmm18,%k1
 59f:	62 c1 fd 48 10 90 f0 	vmovupd -0x10(%r8),%zmm18
 5a6:	ff ff ff 
 5a9:	62 c1 fd 28 28 98 30 	vmovapd 0x30(%r8),%ymm19
 5b0:	00 00 00 
 5b3:	62 a1 fd 48 28 e2    	vmovapd %zmm18,%zmm20
 5b9:	62 a2 9d 48 7f e3    	vpermt2pd %zmm19,%zmm12,%zmm20
 5bf:	62 a1 fd 48 28 ea    	vmovapd %zmm18,%zmm21
 5c5:	62 a2 95 48 7f eb    	vpermt2pd %zmm19,%zmm13,%zmm21
 5cb:	62 a2 8d 48 7f d3    	vpermt2pd %zmm19,%zmm14,%zmm18
 5d1:	62 a2 dd 21 65 9c df 	vblendmpd 0xf50(%rdi,%r11,8),%ymm20,%ymm19{%k1}
 5d8:	50 0f 00 00 
 5dc:	62 81 fd 28 10 34 de 	vmovupd (%r14,%r11,8),%ymm22
 5e3:	62 a1 fd a9 28 fd    	vmovapd %ymm21,%ymm23{%k1}{z}
 5e9:	62 21 cd 20 59 c7    	vmulpd %ymm23,%ymm22,%ymm24
 5ef:	62 41 fd 08 28 48 04 	vmovapd 0x40(%r8),%xmm25
 5f6:	62 42 fd c1 7f 08    	vpermt2pd (%r8),%zmm16,%zmm25{%k1}{z}
 5fc:	62 01 cd 20 59 d1    	vmulpd %ymm25,%ymm22,%ymm26
 602:	62 61 ad 20 59 d5    	vmulpd %ymm5,%ymm26,%ymm26
 608:	62 42 bd 20 ba d0    	vfmsub231pd %ymm8,%ymm24,%ymm26
 60e:	62 22 dd 21 65 1c df 	vblendmpd (%rdi,%r11,8),%ymm20,%ymm27{%k1}
 615:	62 a1 f5 20 59 ff    	vmulpd %ymm23,%ymm17,%ymm23
 61b:	62 01 f5 20 59 c9    	vmulpd %ymm25,%ymm17,%ymm25
 621:	62 61 b5 20 59 cb    	vmulpd %ymm3,%ymm25,%ymm25
 627:	62 62 c5 20 ba cf    	vfmsub231pd %ymm7,%ymm23,%ymm25
 62d:	62 22 f5 20 b8 cb    	vfmadd231pd %ymm19,%ymm17,%ymm25
 633:	62 02 cd 20 a8 da    	vfmadd213pd %ymm26,%ymm22,%ymm27
 639:	62 81 b5 20 5c db    	vsubpd %ymm27,%ymm25,%ymm19
 63f:	62 c2 b5 28 a8 df    	vfmadd213pd %ymm15,%ymm9,%ymm19
 645:	62 22 d5 21 65 8c df 	vblendmpd 0x3598(%rdi,%r11,8),%ymm21,%ymm25{%k1}
 64c:	98 35 00 00 
 650:	62 21 fd a9 28 d2    	vmovapd %ymm18,%ymm26{%k1}{z}
 656:	62 01 cd 20 59 da    	vmulpd %ymm26,%ymm22,%ymm27
 65c:	62 a1 fd a9 28 e4    	vmovapd %ymm20,%ymm20{%k1}{z}
 662:	62 21 cd 20 59 e4    	vmulpd %ymm20,%ymm22,%ymm28
 668:	62 41 9d 20 59 e8    	vmulpd %ymm8,%ymm28,%ymm29
 66e:	62 02 cd 28 ba eb    	vfmsub231pd %ymm27,%ymm6,%ymm29
 674:	62 a1 fd 29 10 ac df 	vmovupd 0x2648(%rdi,%r11,8),%ymm21{%k1}
 67b:	48 26 00 00 
 67f:	62 01 f5 20 59 d2    	vmulpd %ymm26,%ymm17,%ymm26
 685:	62 a1 f5 20 59 e4    	vmulpd %ymm20,%ymm17,%ymm20
 68b:	62 61 dd 20 59 df    	vmulpd %ymm7,%ymm20,%ymm27
 691:	62 02 dd 28 ba da    	vfmsub231pd %ymm26,%ymm4,%ymm27
 697:	62 02 f5 20 b8 d9    	vfmadd231pd %ymm25,%ymm17,%ymm27
 69d:	62 82 cd 20 a8 ed    	vfmadd213pd %ymm29,%ymm22,%ymm21
 6a3:	62 a1 a5 20 5c ed    	vsubpd %ymm21,%ymm27,%ymm21
 6a9:	62 a2 ad 28 a8 eb    	vfmadd213pd %ymm19,%ymm10,%ymm21
 6af:	62 a2 ed 21 65 9c df 	vblendmpd 0x5be0(%rdi,%r11,8),%ymm18,%ymm19{%k1}
 6b6:	e0 5b 00 00 
 6ba:	62 61 bd 20 59 c6    	vmulpd %ymm6,%ymm24,%ymm24
 6c0:	62 a1 fd 29 28 94 df 	vmovapd 0x4c90(%rdi,%r11,8),%ymm18{%k1}
 6c7:	90 4c 00 00 
 6cb:	62 02 d5 28 ba c4    	vfmsub231pd %ymm28,%ymm5,%ymm24
 6d1:	62 e1 c5 20 59 fc    	vmulpd %ymm4,%ymm23,%ymm23
 6d7:	62 a2 e5 28 ba fc    	vfmsub231pd %ymm20,%ymm3,%ymm23
 6dd:	62 a2 f5 20 b8 fb    	vfmadd231pd %ymm19,%ymm17,%ymm23
 6e3:	62 82 cd 20 a8 d0    	vfmadd213pd %ymm24,%ymm22,%ymm18
 6e9:	62 a1 c5 20 5c ca    	vsubpd %ymm18,%ymm23,%ymm17
 6ef:	62 a2 a5 28 a8 cd    	vfmadd213pd %ymm21,%ymm11,%ymm17
 6f5:	62 a1 fd 28 29 0c de 	vmovapd %ymm17,(%rsi,%r11,8)
 6fc:	49 83 c3 04          	add    $0x4,%r11
 700:	49 83 c0 60          	add    $0x60,%r8
 704:	49 83 fb 20          	cmp    $0x20,%r11
 708:	0f 85 72 fe ff ff    	jne    580 <bitcast_dot_fusion+0x580>
 70e:	bb 20 00 00 00       	mov    $0x20,%ebx
 713:	44 8d 34 dd 00 00 00 	lea    0x0(,%rbx,8),%r14d
 71a:	00 
 71b:	48 8b 7d b0          	mov    -0x50(%rbp),%rdi
 71f:	49 8d bc 3e d0 66 00 	lea    0x66d0(%r14,%rdi,1),%rdi
 726:	00 
 727:	41 b8 23 00 00 00    	mov    $0x23,%r8d
 72d:	49 29 d8             	sub    %rbx,%r8
 730:	4c 89 45 b0          	mov    %r8,-0x50(%rbp)
 734:	4c 8b 85 70 ff ff ff 	mov    -0x90(%rbp),%r8
 73b:	4f 8d 9c 06 40 1a 00 	lea    0x1a40(%r14,%r8,1),%r11
 742:	00 
 743:	48 01 d8             	add    %rbx,%rax
 746:	48 8d 1c 5b          	lea    (%rbx,%rbx,2),%rbx
 74a:	4c 8b 45 90          	mov    -0x70(%rbp),%r8
 74e:	49 8d 5c d8 10       	lea    0x10(%r8,%rbx,8),%rbx
 753:	4c 01 f6             	add    %r14,%rsi
 756:	45 31 f6             	xor    %r14d,%r14d
 759:	49 b8 00 00 00 00 00 	movabs $0x0,%r8
 760:	00 00 00 
 763:	c4 c1 7b 10 18       	vmovsd (%r8),%xmm3
 768:	c5 d9 57 e4          	vxorpd %xmm4,%xmm4,%xmm4
 76c:	49 b8 00 00 00 00 00 	movabs $0x0,%r8
 773:	00 00 00 
 776:	c4 c1 7b 10 28       	vmovsd (%r8),%xmm5
 77b:	0f 1f 44 00 00       	nopl   0x0(%rax,%rax,1)
 780:	c4 81 7b 10 34 f3    	vmovsd (%r11,%r14,8),%xmm6
 786:	c4 a1 79 90 0c 30    	kmovb  (%rax,%r14,1),%k1
 78c:	c4 41 7b 10 0f       	vmovsd (%r15),%xmm9
 791:	c5 79 2e cb          	vucomisd %xmm3,%xmm9
 795:	49 89 f0             	mov    %rsi,%r8
 798:	48 89 c6             	mov    %rax,%rsi
 79b:	4c 89 e0             	mov    %r12,%rax
 79e:	4d 89 fc             	mov    %r15,%r12
 7a1:	41 0f 97 c7          	seta   %r15b
 7a5:	c4 c1 7b 92 d7       	kmovd  %r15d,%k2
 7aa:	4d 89 e7             	mov    %r12,%r15
 7ad:	49 89 c4             	mov    %rax,%r12
 7b0:	48 89 f0             	mov    %rsi,%rax
 7b3:	4c 89 c6             	mov    %r8,%rsi
 7b6:	c5 fb 10 ba b8 0b 00 	vmovsd 0xbb8(%rdx),%xmm7
 7bd:	00 
 7be:	c5 c3 58 b9 30 02 00 	vaddsd 0x230(%rcx),%xmm7,%xmm7
 7c5:	00 
 7c6:	c4 41 7b 10 14 24    	vmovsd (%r12),%xmm10
 7cc:	c5 2b 5f c4          	vmaxsd %xmm4,%xmm10,%xmm8
 7d0:	62 d1 af 08 c2 da 03 	vcmpunordsd %xmm10,%xmm10,%k3
 7d7:	62 51 bf 0b 10 c2    	vmovsd %xmm10,%xmm8,%xmm8{%k3}
 7dd:	c4 41 53 5d c0       	vminsd %xmm8,%xmm5,%xmm8
 7e2:	62 51 bf 8a 10 d8    	vmovsd %xmm8,%xmm8,%xmm11{%k2}{z}
 7e8:	c4 c2 a1 b9 79 08    	vfmadd231sd 0x8(%r9),%xmm11,%xmm7
 7ee:	c4 c1 43 5c ba 38 0c 	vsubsd 0xc38(%r10),%xmm7,%xmm7
 7f5:	00 00 
 7f7:	c5 7b 10 82 98 0b 00 	vmovsd 0xb98(%rdx),%xmm8
 7fe:	00 
 7ff:	c5 3b 58 81 28 02 00 	vaddsd 0x228(%rcx),%xmm8,%xmm8
 806:	00 
 807:	c4 42 a1 b9 01       	vfmadd231sd (%r9),%xmm11,%xmm8
 80c:	c4 41 3b 5c 82 18 0c 	vsubsd 0xc18(%r10),%xmm8,%xmm8
 813:	00 00 
 815:	c5 7b 10 a2 98 02 00 	vmovsd 0x298(%rdx),%xmm12
 81c:	00 
 81d:	c5 7b 10 aa b8 02 00 	vmovsd 0x2b8(%rdx),%xmm13
 824:	00 
 825:	c5 13 58 a9 80 00 00 	vaddsd 0x80(%rcx),%xmm13,%xmm13
 82c:	00 
 82d:	62 51 af 8a 10 d2    	vmovsd %xmm10,%xmm10,%xmm10{%k2}{z}
 833:	62 d1 af 08 c2 da 03 	vcmpunordsd %xmm10,%xmm10,%k3
 83a:	c5 2b 5f f4          	vmaxsd %xmm4,%xmm10,%xmm14
 83e:	62 51 8f 0b 10 f2    	vmovsd %xmm10,%xmm14,%xmm14{%k3}
 844:	c4 41 53 5d f6       	vminsd %xmm14,%xmm5,%xmm14
 849:	4c 8b 85 78 ff ff ff 	mov    -0x88(%rbp),%r8
 850:	c4 41 7b 10 38       	vmovsd (%r8),%xmm15
 855:	4c 8b 45 a0          	mov    -0x60(%rbp),%r8
 859:	62 c1 ff 08 10 00    	vmovsd (%r8),%xmm16
 85f:	62 e1 ff 00 5f cc    	vmaxsd %xmm4,%xmm16,%xmm17
 865:	62 b1 ff 00 c2 d8 03 	vcmpunordsd %xmm16,%xmm16,%k3
 86c:	62 a1 f7 03 10 c8    	vmovsd %xmm16,%xmm17,%xmm17{%k3}
 872:	62 a1 d7 08 5d c1    	vminsd %xmm17,%xmm5,%xmm16
 878:	4c 8b 45 80          	mov    -0x80(%rbp),%r8
 87c:	62 c1 ff 08 10 08    	vmovsd (%r8),%xmm17
 882:	62 a1 f7 00 59 c9    	vmulsd %xmm17,%xmm17,%xmm17
 888:	62 c2 85 08 bb c9    	vfmsub231sd %xmm9,%xmm15,%xmm17
 88e:	4c 8b 45 88          	mov    -0x78(%rbp),%r8
 892:	c4 41 7b 10 08       	vmovsd (%r8),%xmm9
 897:	62 e1 b7 08 5f d4    	vmaxsd %xmm4,%xmm9,%xmm18
 89d:	62 d1 b7 08 c2 d9 03 	vcmpunordsd %xmm9,%xmm9,%k3
 8a4:	62 c1 ef 03 10 d1    	vmovsd %xmm9,%xmm18,%xmm18{%k3}
 8aa:	62 31 d7 08 5d ca    	vminsd %xmm18,%xmm5,%xmm9
 8b0:	62 b1 e7 08 c2 d9 01 	vcmpltsd %xmm17,%xmm3,%k3
 8b7:	62 51 b7 8b 10 c9    	vmovsd %xmm9,%xmm9,%xmm9{%k3}{z}
 8bd:	4c 8b 45 a8          	mov    -0x58(%rbp),%r8
 8c1:	62 c1 ff 08 10 08    	vmovsd (%r8),%xmm17
 8c7:	62 e1 f7 00 5f d4    	vmaxsd %xmm4,%xmm17,%xmm18
 8cd:	62 b1 f7 00 c2 d9 03 	vcmpunordsd %xmm17,%xmm17,%k3
 8d4:	62 a1 ef 03 10 d1    	vmovsd %xmm17,%xmm18,%xmm18{%k3}
 8da:	62 a1 d7 08 5d ca    	vminsd %xmm18,%xmm5,%xmm17
 8e0:	62 c1 f7 02 10 c9    	vmovsd %xmm9,%xmm17,%xmm17{%k2}
 8e6:	62 d1 af 08 c2 d6 04 	vcmpneqsd %xmm14,%xmm10,%k2
 8ed:	62 a1 f7 02 10 c8    	vmovsd %xmm16,%xmm17,%xmm17{%k2}
 8f3:	62 d1 e7 08 c2 d7 01 	vcmpltsd %xmm15,%xmm3,%k2
 8fa:	62 31 f7 82 10 f1    	vmovsd %xmm17,%xmm17,%xmm14{%k2}{z}
 900:	c4 42 89 b9 6d 08    	vfmadd231sd 0x8(%r13),%xmm14,%xmm13
 906:	c4 41 13 5c 8a 38 05 	vsubsd 0x538(%r10),%xmm13,%xmm9
 90d:	00 00 
 90f:	c5 1b 58 51 78       	vaddsd 0x78(%rcx),%xmm12,%xmm10
 914:	c4 42 89 b9 55 00    	vfmadd231sd 0x0(%r13),%xmm14,%xmm10
 91a:	c4 41 2b 5c 92 18 05 	vsubsd 0x518(%r10),%xmm10,%xmm10
 921:	00 00 
 923:	c5 7b 10 a2 d8 0b 00 	vmovsd 0xbd8(%rdx),%xmm12
 92a:	00 
 92b:	c5 1b 58 a1 38 02 00 	vaddsd 0x238(%rcx),%xmm12,%xmm12
 932:	00 
 933:	c4 42 a1 b9 61 10    	vfmadd231sd 0x10(%r9),%xmm11,%xmm12
 939:	c4 41 1b 5c 9a 58 0c 	vsubsd 0xc58(%r10),%xmm12,%xmm11
 940:	00 00 
 942:	c5 7b 10 a2 d8 02 00 	vmovsd 0x2d8(%rdx),%xmm12
 949:	00 
 94a:	c5 1b 58 a1 88 00 00 	vaddsd 0x88(%rcx),%xmm12,%xmm12
 951:	00 
 952:	c4 42 89 b9 65 10    	vfmadd231sd 0x10(%r13),%xmm14,%xmm12
 958:	c4 41 1b 5c aa 58 05 	vsubsd 0x558(%r10),%xmm12,%xmm13
 95f:	00 00 
 961:	c5 7b 10 73 f0       	vmovsd -0x10(%rbx),%xmm14
 966:	c5 7b 10 63 f8       	vmovsd -0x8(%rbx),%xmm12
 96b:	c4 41 79 28 fe       	vmovapd %xmm14,%xmm15
 970:	62 c1 8f 89 10 c6    	vmovsd %xmm14,%xmm14,%xmm16{%k1}{z}
 976:	62 31 ff 09 10 b4 f7 	vmovsd -0x4c90(%rdi,%r14,8),%xmm14{%k1}
 97d:	70 b3 ff ff 
 981:	62 81 ff 08 10 8c f3 	vmovsd -0xf50(%r11,%r14,8),%xmm17
 988:	b0 f0 ff ff 
 98c:	62 c1 9f 89 10 d4    	vmovsd %xmm12,%xmm12,%xmm18{%k1}{z}
 992:	62 a1 f7 00 59 da    	vmulsd %xmm18,%xmm17,%xmm19
 998:	62 e1 ff 08 10 23    	vmovsd (%rbx),%xmm20
 99e:	62 a1 df 81 10 ec    	vmovsd %xmm20,%xmm20,%xmm21{%k1}{z}
 9a4:	62 a1 f7 00 59 f5    	vmulsd %xmm21,%xmm17,%xmm22
 9aa:	62 c1 cf 00 59 f9    	vmulsd %xmm9,%xmm22,%xmm23
 9b0:	62 c2 e5 00 bb fd    	vfmsub231sd %xmm13,%xmm19,%xmm23
 9b6:	62 31 ff 09 10 bc f7 	vmovsd -0x5be0(%rdi,%r14,8),%xmm15{%k1}
 9bd:	20 a4 ff ff 
 9c1:	62 a1 cf 08 59 d2    	vmulsd %xmm18,%xmm6,%xmm18
 9c7:	62 a1 cf 08 59 ed    	vmulsd %xmm21,%xmm6,%xmm21
 9cd:	62 61 d7 00 59 c7    	vmulsd %xmm7,%xmm21,%xmm24
 9d3:	62 42 ed 00 bb c3    	vfmsub231sd %xmm11,%xmm18,%xmm24
 9d9:	62 42 cd 08 b9 c6    	vfmadd231sd %xmm14,%xmm6,%xmm24
 9df:	62 32 f5 00 a9 ff    	vfmadd213sd %xmm23,%xmm17,%xmm15
 9e5:	62 51 bf 00 5c f7    	vsubsd %xmm15,%xmm24,%xmm14
 9eb:	c4 62 f9 a9 f4       	vfmadd213sd %xmm4,%xmm0,%xmm14
 9f0:	c4 41 79 28 fc       	vmovapd %xmm12,%xmm15
 9f5:	62 31 ff 09 10 bc f7 	vmovsd -0x2648(%rdi,%r14,8),%xmm15{%k1}
 9fc:	b8 d9 ff ff 
 a00:	62 a1 f7 00 59 f8    	vmulsd %xmm16,%xmm17,%xmm23
 a06:	62 51 c7 00 59 ed    	vmulsd %xmm13,%xmm23,%xmm13
 a0c:	62 31 ff 09 10 a4 f7 	vmovsd -0x3598(%rdi,%r14,8),%xmm12{%k1}
 a13:	68 ca ff ff 
 a17:	62 32 ad 08 bb ee    	vfmsub231sd %xmm22,%xmm10,%xmm13
 a1d:	62 a1 cf 08 59 c0    	vmulsd %xmm16,%xmm6,%xmm16
 a23:	62 51 ff 00 59 db    	vmulsd %xmm11,%xmm16,%xmm11
 a29:	62 32 bd 08 bb dd    	vfmsub231sd %xmm21,%xmm8,%xmm11
 a2f:	c4 42 c9 b9 df       	vfmadd231sd %xmm15,%xmm6,%xmm11
 a34:	62 52 f5 00 a9 e5    	vfmadd213sd %xmm13,%xmm17,%xmm12
 a3a:	c4 41 23 5c dc       	vsubsd %xmm12,%xmm11,%xmm11
 a3f:	c4 42 f1 a9 de       	vfmadd213sd %xmm14,%xmm1,%xmm11
 a44:	62 31 fd 08 28 e4    	vmovapd %xmm20,%xmm12
 a4a:	62 31 ff 09 10 24 f7 	vmovsd (%rdi,%r14,8),%xmm12{%k1}
 a51:	62 51 e7 00 59 d2    	vmulsd %xmm10,%xmm19,%xmm10
 a57:	62 52 c5 00 bb d1    	vfmsub231sd %xmm9,%xmm23,%xmm10
 a5d:	62 a1 ff 09 10 a4 f7 	vmovsd -0xf50(%rdi,%r14,8),%xmm20{%k1}
 a64:	b0 f0 ff ff 
 a68:	62 51 ef 00 59 c0    	vmulsd %xmm8,%xmm18,%xmm8
 a6e:	62 72 fd 00 bb c7    	vfmsub231sd %xmm7,%xmm16,%xmm8
 a74:	c4 42 c9 b9 c4       	vfmadd231sd %xmm12,%xmm6,%xmm8
 a79:	62 c2 f5 00 a9 e2    	vfmadd213sd %xmm10,%xmm17,%xmm20
 a7f:	62 b1 bf 08 5c f4    	vsubsd %xmm20,%xmm8,%xmm6
 a85:	c4 c2 e9 a9 f3       	vfmadd213sd %xmm11,%xmm2,%xmm6
 a8a:	c4 a1 7b 11 34 f6    	vmovsd %xmm6,(%rsi,%r14,8)
 a90:	49 ff c6             	inc    %r14
 a93:	48 83 c3 18          	add    $0x18,%rbx
 a97:	4c 39 75 b0          	cmp    %r14,-0x50(%rbp)
 a9b:	0f 85 df fc ff ff    	jne    780 <bitcast_dot_fusion+0x780>
 aa1:	31 c0                	xor    %eax,%eax
 aa3:	5b                   	pop    %rbx
 aa4:	41 5c                	pop    %r12
 aa6:	41 5d                	pop    %r13
 aa8:	41 5e                	pop    %r14
 aaa:	41 5f                	pop    %r15
 aac:	5d                   	pop    %rbp
 aad:	c5 f8 77             	vzeroupper
 ab0:	c3                   	ret
