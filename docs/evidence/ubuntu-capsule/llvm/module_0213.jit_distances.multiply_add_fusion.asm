
/home/ubuntu/HPX_LOCO_2/htmr-oracle/capsule-xla/module_0213.jit_distances.obj-file.multiply_add_fusion_kernel_module.o:     file format elf64-x86-64


Disassembly of section .ltext:

0000000000000000 <multiply_add_fusion>:
   0:	55                   	push   %rbp
   1:	48 89 e5             	mov    %rsp,%rbp
   4:	41 57                	push   %r15
   6:	41 56                	push   %r14
   8:	41 54                	push   %r12
   a:	53                   	push   %rbx
   b:	4c 8b 5f 18          	mov    0x18(%rdi),%r11
   f:	49 8b 03             	mov    (%r11),%rax
  12:	49 8b 4b 10          	mov    0x10(%r11),%rcx
  16:	49 8b 53 20          	mov    0x20(%r11),%rdx
  1a:	49 8b 73 30          	mov    0x30(%r11),%rsi
  1e:	49 8b 7b 40          	mov    0x40(%r11),%rdi
  22:	4d 8b 43 50          	mov    0x50(%r11),%r8
  26:	4d 8b 4b 60          	mov    0x60(%r11),%r9
  2a:	4d 8b 53 70          	mov    0x70(%r11),%r10
  2e:	4d 8b 9b 80 00 00 00 	mov    0x80(%r11),%r11
  35:	45 31 ff             	xor    %r15d,%r15d
  38:	48 bb 00 00 00 00 00 	movabs $0x0,%rbx
  3f:	00 00 00 
  42:	c4 e2 7d 19 03       	vbroadcastsd (%rbx),%ymm0
  47:	c5 f1 57 c9          	vxorpd %xmm1,%xmm1,%xmm1
  4b:	49 be 00 00 00 00 00 	movabs $0x0,%r14
  52:	00 00 00 
  55:	c4 c2 7d 19 16       	vbroadcastsd (%r14),%ymm2
  5a:	49 bc 00 00 00 00 00 	movabs $0x0,%r12
  61:	00 00 00 
  64:	c4 c1 7d 28 1c 24    	vmovapd (%r12),%ymm3
  6a:	49 bc 00 00 00 00 00 	movabs $0x0,%r12
  71:	00 00 00 
  74:	c4 c1 7d 28 24 24    	vmovapd (%r12),%ymm4
  7a:	49 bc 00 00 00 00 00 	movabs $0x0,%r12
  81:	00 00 00 
  84:	c4 c1 7d 28 2c 24    	vmovapd (%r12),%ymm5
  8a:	49 bc 00 00 00 00 00 	movabs $0x0,%r12
  91:	00 00 00 
  94:	c4 c1 7d 28 34 24    	vmovapd (%r12),%ymm6
  9a:	49 bc 00 00 00 00 00 	movabs $0x0,%r12
  a1:	00 00 00 
  a4:	62 d1 fd 48 28 3c 24 	vmovapd (%r12),%zmm7
  ab:	45 31 e4             	xor    %r12d,%r12d
  ae:	66 90                	xchg   %ax,%ax
  b0:	c4 01 7d 10 04 20    	vmovupd (%r8,%r12,1),%ymm8
  b6:	c4 01 7d 10 0c 21    	vmovupd (%r9,%r12,1),%ymm9
  bc:	c4 01 7d 10 14 22    	vmovupd (%r10,%r12,1),%ymm10
  c2:	c4 41 3d 59 c0       	vmulpd %ymm8,%ymm8,%ymm8
  c7:	c4 42 b5 ba c2       	vfmsub231pd %ymm10,%ymm9,%ymm8
  cc:	c4 21 7d 10 1c 27    	vmovupd (%rdi,%r12,1),%ymm11
  d2:	62 d1 fd 28 c2 d0 01 	vcmpltpd %ymm8,%ymm0,%k2
  d9:	c5 25 5f c1          	vmaxpd %ymm1,%ymm11,%ymm8
  dd:	62 d1 a5 28 c2 cb 03 	vcmpunordpd %ymm11,%ymm11,%k1
  e4:	62 51 fd 29 28 c3    	vmovapd %ymm11,%ymm8{%k1}
  ea:	c4 21 7d 10 1c 26    	vmovupd (%rsi,%r12,1),%ymm11
  f0:	62 d1 fd 28 c2 ca 01 	vcmpltpd %ymm10,%ymm0,%k1
  f7:	62 31 fd a9 10 14 22 	vmovupd (%rdx,%r12,1),%ymm10{%k1}{z}
  fe:	c5 2d 5f e1          	vmaxpd %ymm1,%ymm10,%ymm12
 102:	62 d1 ad 28 c2 da 03 	vcmpunordpd %ymm10,%ymm10,%k3
 109:	62 51 fd 2b 28 e2    	vmovapd %ymm10,%ymm12{%k3}
 10f:	c4 41 6d 5d e4       	vminpd %ymm12,%ymm2,%ymm12
 114:	62 51 ed aa 5d c0    	vminpd %ymm8,%ymm2,%ymm8{%k2}{z}
 11a:	c5 25 5f e9          	vmaxpd %ymm1,%ymm11,%ymm13
 11e:	62 d1 a5 28 c2 d3 03 	vcmpunordpd %ymm11,%ymm11,%k2
 125:	62 51 fd 2a 28 eb    	vmovapd %ymm11,%ymm13{%k2}
 12b:	c4 41 6d 5d dd       	vminpd %ymm13,%ymm2,%ymm11
 130:	62 d1 ad 28 c2 d4 04 	vcmpneqpd %ymm12,%ymm10,%k2
 137:	c4 21 7d 10 14 21    	vmovupd (%rcx,%r12,1),%ymm10
 13d:	62 d1 fd 28 c2 d9 01 	vcmpltpd %ymm9,%ymm0,%k3
 144:	62 51 fd 29 28 d8    	vmovapd %ymm8,%ymm11{%k1}
 14a:	c5 2d 5f c1          	vmaxpd %ymm1,%ymm10,%ymm8
 14e:	62 d1 ad 28 c2 ca 03 	vcmpunordpd %ymm10,%ymm10,%k1
 155:	62 51 fd 29 28 c2    	vmovapd %ymm10,%ymm8{%k1}
 15b:	62 51 ed 2a 5d d8    	vminpd %ymm8,%ymm2,%ymm11{%k2}
 161:	62 51 fd ab 28 c3    	vmovapd %ymm11,%ymm8{%k3}{z}
 167:	62 31 fd 48 10 0c 38 	vmovupd (%rax,%r15,1),%zmm9
 16e:	c4 21 7d 10 54 38 40 	vmovupd 0x40(%rax,%r15,1),%ymm10
 175:	62 51 fd 48 28 d9    	vmovapd %zmm9,%zmm11
 17b:	62 52 e5 48 7f da    	vpermt2pd %zmm10,%zmm3,%zmm11
 181:	62 51 fd 48 28 e1    	vmovapd %zmm9,%zmm12
 187:	62 52 dd 48 7f e2    	vpermt2pd %zmm10,%zmm4,%zmm12
 18d:	62 52 d5 48 7f ca    	vpermt2pd %zmm10,%zmm5,%zmm9
 193:	62 11 fd 48 10 14 3b 	vmovupd (%r11,%r15,1),%zmm10
 19a:	c4 01 7d 10 6c 3b 40 	vmovupd 0x40(%r11,%r15,1),%ymm13
 1a1:	62 51 fd 48 28 f2    	vmovapd %zmm10,%zmm14
 1a7:	62 52 e5 48 7f f5    	vpermt2pd %zmm13,%zmm3,%zmm14
 1ad:	62 51 fd 48 28 fa    	vmovapd %zmm10,%zmm15
 1b3:	62 52 dd 48 7f fd    	vpermt2pd %zmm13,%zmm4,%zmm15
 1b9:	c4 42 bd b8 f3       	vfmadd231pd %ymm11,%ymm8,%ymm14
 1be:	c4 42 bd b8 fc       	vfmadd231pd %ymm12,%ymm8,%ymm15
 1c3:	c4 41 3d 59 c1       	vmulpd %ymm9,%ymm8,%ymm8
 1c8:	62 53 8d 48 1a cf 01 	vinsertf64x4 $0x1,%ymm15,%zmm14,%zmm9
 1cf:	62 52 d5 48 7f d5    	vpermt2pd %zmm13,%zmm5,%zmm10
 1d5:	62 51 ad 48 58 c0    	vaddpd %zmm8,%zmm10,%zmm8
 1db:	62 51 fd 48 28 d1    	vmovapd %zmm9,%zmm10
 1e1:	62 52 c5 48 7f c8    	vpermt2pd %zmm8,%zmm7,%zmm9
 1e7:	62 31 fd 48 11 0c 38 	vmovupd %zmm9,(%rax,%r15,1)
 1ee:	62 52 cd 48 7f d0    	vpermt2pd %zmm8,%zmm6,%zmm10
 1f4:	c4 21 7d 11 54 38 40 	vmovupd %ymm10,0x40(%rax,%r15,1)
 1fb:	49 83 c4 20          	add    $0x20,%r12
 1ff:	49 83 c7 60          	add    $0x60,%r15
 203:	49 81 fc 00 11 00 00 	cmp    $0x1100,%r12
 20a:	0f 85 a0 fe ff ff    	jne    b0 <multiply_add_fusion+0xb0>
 210:	41 bf 62 06 00 00    	mov    $0x662,%r15d
 216:	45 31 e4             	xor    %r12d,%r12d
 219:	c5 f9 57 c0          	vxorpd %xmm0,%xmm0,%xmm0
 21d:	c4 c1 7b 10 0e       	vmovsd (%r14),%xmm1
 222:	c5 fb 10 13          	vmovsd (%rbx),%xmm2
 226:	66 2e 0f 1f 84 00 00 	cs nopw 0x0(%rax,%rax,1)
 22d:	00 00 00 
 230:	c4 81 7b 10 9c 20 00 	vmovsd 0x1100(%r8,%r12,1),%xmm3
 237:	11 00 00 
 23a:	c4 81 7b 10 a4 21 00 	vmovsd 0x1100(%r9,%r12,1),%xmm4
 241:	11 00 00 
 244:	c4 81 7b 10 ac 22 00 	vmovsd 0x1100(%r10,%r12,1),%xmm5
 24b:	11 00 00 
 24e:	c5 e3 59 db          	vmulsd %xmm3,%xmm3,%xmm3
 252:	c4 e2 d9 bb dd       	vfmsub231sd %xmm5,%xmm4,%xmm3
 257:	c4 a1 7b 10 b4 27 00 	vmovsd 0x1100(%rdi,%r12,1),%xmm6
 25e:	11 00 00 
 261:	62 f1 cf 08 c2 ce 03 	vcmpunordsd %xmm6,%xmm6,%k1
 268:	c5 cb 5f f8          	vmaxsd %xmm0,%xmm6,%xmm7
 26c:	62 f1 c7 09 10 fe    	vmovsd %xmm6,%xmm7,%xmm7{%k1}
 272:	c5 f3 5d f7          	vminsd %xmm7,%xmm1,%xmm6
 276:	c4 a1 7b 10 bc 26 00 	vmovsd 0x1100(%rsi,%r12,1),%xmm7
 27d:	11 00 00 
 280:	c5 f9 2e ea          	vucomisd %xmm2,%xmm5
 284:	0f 97 c3             	seta   %bl
 287:	c5 fb 92 cb          	kmovd  %ebx,%k1
 28b:	62 b1 ff 89 10 ac 22 	vmovsd 0x1100(%rdx,%r12,1),%xmm5{%k1}{z}
 292:	00 11 00 00 
 296:	62 f1 d7 08 c2 d5 03 	vcmpunordsd %xmm5,%xmm5,%k2
 29d:	c5 53 5f c0          	vmaxsd %xmm0,%xmm5,%xmm8
 2a1:	62 71 bf 0a 10 c5    	vmovsd %xmm5,%xmm8,%xmm8{%k2}
 2a7:	c4 41 73 5d c0       	vminsd %xmm8,%xmm1,%xmm8
 2ac:	62 f1 ef 08 c2 d3 01 	vcmpltsd %xmm3,%xmm2,%k2
 2b3:	62 f1 cf 8a 10 de    	vmovsd %xmm6,%xmm6,%xmm3{%k2}{z}
 2b9:	62 f1 c7 08 c2 d7 03 	vcmpunordsd %xmm7,%xmm7,%k2
 2c0:	c5 c3 5f f0          	vmaxsd %xmm0,%xmm7,%xmm6
 2c4:	62 f1 cf 0a 10 f7    	vmovsd %xmm7,%xmm6,%xmm6{%k2}
 2ca:	c5 f3 5d f6          	vminsd %xmm6,%xmm1,%xmm6
 2ce:	c4 a1 7b 10 bc 21 00 	vmovsd 0x1100(%rcx,%r12,1),%xmm7
 2d5:	11 00 00 
 2d8:	62 f1 cf 09 10 f3    	vmovsd %xmm3,%xmm6,%xmm6{%k1}
 2de:	62 f1 c7 08 c2 cf 03 	vcmpunordsd %xmm7,%xmm7,%k1
 2e5:	c5 c3 5f d8          	vmaxsd %xmm0,%xmm7,%xmm3
 2e9:	62 f1 e7 09 10 df    	vmovsd %xmm7,%xmm3,%xmm3{%k1}
 2ef:	c5 f3 5d db          	vminsd %xmm3,%xmm1,%xmm3
 2f3:	62 d1 d7 08 c2 c8 04 	vcmpneqsd %xmm8,%xmm5,%k1
 2fa:	62 f1 cf 09 10 f3    	vmovsd %xmm3,%xmm6,%xmm6{%k1}
 300:	62 f1 ef 08 c2 cc 01 	vcmpltsd %xmm4,%xmm2,%k1
 307:	62 f1 cf 89 10 de    	vmovsd %xmm6,%xmm6,%xmm3{%k1}{z}
 30d:	c4 a1 7b 10 64 f8 f0 	vmovsd -0x10(%rax,%r15,8),%xmm4
 314:	c4 a1 7b 10 6c f8 f8 	vmovsd -0x8(%rax,%r15,8),%xmm5
 31b:	c4 82 e1 a9 64 fb f0 	vfmadd213sd -0x10(%r11,%r15,8),%xmm3,%xmm4
 322:	c4 a1 7b 11 64 f8 f0 	vmovsd %xmm4,-0x10(%rax,%r15,8)
 329:	c4 82 e1 a9 6c fb f8 	vfmadd213sd -0x8(%r11,%r15,8),%xmm3,%xmm5
 330:	c4 a1 7b 11 6c f8 f8 	vmovsd %xmm5,-0x8(%rax,%r15,8)
 337:	c4 a1 7b 10 24 f8    	vmovsd (%rax,%r15,8),%xmm4
 33d:	c4 82 e1 a9 24 fb    	vfmadd213sd (%r11,%r15,8),%xmm3,%xmm4
 343:	c4 a1 7b 11 24 f8    	vmovsd %xmm4,(%rax,%r15,8)
 349:	49 83 c4 08          	add    $0x8,%r12
 34d:	49 83 c7 03          	add    $0x3,%r15
 351:	49 83 fc 08          	cmp    $0x8,%r12
 355:	0f 85 d5 fe ff ff    	jne    230 <multiply_add_fusion+0x230>
 35b:	31 c0                	xor    %eax,%eax
 35d:	5b                   	pop    %rbx
 35e:	41 5c                	pop    %r12
 360:	41 5e                	pop    %r14
 362:	41 5f                	pop    %r15
 364:	5d                   	pop    %rbp
 365:	c5 f8 77             	vzeroupper
 368:	c3                   	ret
