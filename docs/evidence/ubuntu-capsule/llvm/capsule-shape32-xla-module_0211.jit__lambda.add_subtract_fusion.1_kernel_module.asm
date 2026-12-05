
/home/ubuntu/HPX_LOCO_2/htmr-oracle/capsule-shape32-xla/module_0211.jit__lambda.obj-file.add_subtract_fusion.1_kernel_module.o:     file format elf64-x86-64


Disassembly of section .ltext:

0000000000000000 <add_subtract_fusion.1>:
   0:	55                   	push   %rbp
   1:	48 89 e5             	mov    %rsp,%rbp
   4:	41 57                	push   %r15
   6:	41 56                	push   %r14
   8:	41 55                	push   %r13
   a:	41 54                	push   %r12
   c:	53                   	push   %rbx
   d:	4c 8b 7f 18          	mov    0x18(%rdi),%r15
  11:	49 8b 07             	mov    (%r15),%rax
  14:	49 8b 4f 10          	mov    0x10(%r15),%rcx
  18:	49 8b 57 20          	mov    0x20(%r15),%rdx
  1c:	49 8b 77 30          	mov    0x30(%r15),%rsi
  20:	49 8b 7f 40          	mov    0x40(%r15),%rdi
  24:	4d 8b 47 50          	mov    0x50(%r15),%r8
  28:	4d 8b 4f 60          	mov    0x60(%r15),%r9
  2c:	4d 8b 57 70          	mov    0x70(%r15),%r10
  30:	4d 8b 9f 80 00 00 00 	mov    0x80(%r15),%r11
  37:	49 8b 9f 90 00 00 00 	mov    0x90(%r15),%rbx
  3e:	4d 8b b7 a0 00 00 00 	mov    0xa0(%r15),%r14
  45:	4d 8b bf b0 00 00 00 	mov    0xb0(%r15),%r15
  4c:	49 bc 00 00 00 00 00 	movabs $0x0,%r12
  53:	00 00 00 
  56:	c4 c2 7d 19 04 24    	vbroadcastsd (%r12),%ymm0
  5c:	49 bc 00 00 00 00 00 	movabs $0x0,%r12
  63:	00 00 00 
  66:	c4 c2 7d 19 0c 24    	vbroadcastsd (%r12),%ymm1
  6c:	49 bc 00 00 00 00 00 	movabs $0x0,%r12
  73:	00 00 00 
  76:	c4 c1 7d 28 14 24    	vmovapd (%r12),%ymm2
  7c:	49 bc 00 00 00 00 00 	movabs $0x0,%r12
  83:	00 00 00 
  86:	c4 c1 7d 28 1c 24    	vmovapd (%r12),%ymm3
  8c:	49 bc 00 00 00 00 00 	movabs $0x0,%r12
  93:	00 00 00 
  96:	c4 c1 7d 28 24 24    	vmovapd (%r12),%ymm4
  9c:	49 bc 00 00 00 00 00 	movabs $0x0,%r12
  a3:	00 00 00 
  a6:	c4 c1 7d 28 2c 24    	vmovapd (%r12),%ymm5
  ac:	49 bc 00 00 00 00 00 	movabs $0x0,%r12
  b3:	00 00 00 
  b6:	62 d1 fd 48 28 34 24 	vmovapd (%r12),%zmm6
  bd:	45 31 e4             	xor    %r12d,%r12d
  c0:	c5 c1 57 ff          	vxorpd %xmm7,%xmm7,%xmm7
  c4:	45 31 ed             	xor    %r13d,%r13d
  c7:	66 0f 1f 84 00 00 00 	nopw   0x0(%rax,%rax,1)
  ce:	00 00 
  d0:	c4 01 7d 10 0c 2b    	vmovupd (%r11,%r13,1),%ymm9
  d6:	62 d1 fd 28 c2 c9 01 	vcmpltpd %ymm9,%ymm0,%k1
  dd:	62 31 fd a9 10 14 2e 	vmovupd (%rsi,%r13,1),%ymm10{%k1}{z}
  e4:	c5 2d 5f c7          	vmaxpd %ymm7,%ymm10,%ymm8
  e8:	62 d1 ad 28 c2 d2 03 	vcmpunordpd %ymm10,%ymm10,%k2
  ef:	62 51 fd 2a 28 c2    	vmovapd %ymm10,%ymm8{%k2}
  f5:	c4 41 75 5d c0       	vminpd %ymm8,%ymm1,%ymm8
  fa:	c4 01 7d 10 1c 29    	vmovupd (%r9,%r13,1),%ymm11
 100:	c4 01 7d 10 24 2a    	vmovupd (%r10,%r13,1),%ymm12
 106:	c4 41 25 59 db       	vmulpd %ymm11,%ymm11,%ymm11
 10b:	c4 42 9d ba d9       	vfmsub231pd %ymm9,%ymm12,%ymm11
 110:	c4 01 7d 10 0c 28    	vmovupd (%r8,%r13,1),%ymm9
 116:	62 d1 fd 28 c2 d3 01 	vcmpltpd %ymm11,%ymm0,%k2
 11d:	c5 35 5f df          	vmaxpd %ymm7,%ymm9,%ymm11
 121:	62 d1 b5 28 c2 d9 03 	vcmpunordpd %ymm9,%ymm9,%k3
 128:	62 51 fd 2b 28 d9    	vmovapd %ymm9,%ymm11{%k3}
 12e:	c4 21 7d 10 0c 2f    	vmovupd (%rdi,%r13,1),%ymm9
 134:	62 51 f5 aa 5d db    	vminpd %ymm11,%ymm1,%ymm11{%k2}{z}
 13a:	c5 35 5f ef          	vmaxpd %ymm7,%ymm9,%ymm13
 13e:	62 d1 b5 28 c2 d1 03 	vcmpunordpd %ymm9,%ymm9,%k2
 145:	62 51 fd 2a 28 e9    	vmovapd %ymm9,%ymm13{%k2}
 14b:	c4 41 75 5d cd       	vminpd %ymm13,%ymm1,%ymm9
 150:	62 d1 ad 28 c2 d0 04 	vcmpneqpd %ymm8,%ymm10,%k2
 157:	c4 21 7d 10 14 29    	vmovupd (%rcx,%r13,1),%ymm10
 15d:	62 d1 fd 28 c2 dc 01 	vcmpltpd %ymm12,%ymm0,%k3
 164:	62 51 fd 29 28 cb    	vmovapd %ymm11,%ymm9{%k1}
 16a:	c5 2d 5f df          	vmaxpd %ymm7,%ymm10,%ymm11
 16e:	62 d1 ad 28 c2 ca 03 	vcmpunordpd %ymm10,%ymm10,%k1
 175:	62 51 fd 29 28 da    	vmovapd %ymm10,%ymm11{%k1}
 17b:	62 51 f5 2a 5d cb    	vminpd %ymm11,%ymm1,%ymm9{%k2}
 181:	62 51 fd ab 28 c9    	vmovapd %ymm9,%ymm9{%k3}{z}
 187:	62 31 fd 48 10 14 22 	vmovupd (%rdx,%r12,1),%zmm10
 18e:	c4 21 7d 10 5c 22 40 	vmovupd 0x40(%rdx,%r12,1),%ymm11
 195:	62 51 fd 48 28 e2    	vmovapd %zmm10,%zmm12
 19b:	62 52 ed 48 7f e3    	vpermt2pd %zmm11,%zmm2,%zmm12
 1a1:	62 51 fd 48 28 ea    	vmovapd %zmm10,%zmm13
 1a7:	62 52 e5 48 7f eb    	vpermt2pd %zmm11,%zmm3,%zmm13
 1ad:	62 52 dd 48 7f d3    	vpermt2pd %zmm11,%zmm4,%zmm10
 1b3:	62 31 fd 48 10 1c 20 	vmovupd (%rax,%r12,1),%zmm11
 1ba:	c4 21 7d 10 74 20 40 	vmovupd 0x40(%rax,%r12,1),%ymm14
 1c1:	62 51 fd 48 28 fb    	vmovapd %zmm11,%zmm15
 1c7:	62 52 ed 48 7f fe    	vpermt2pd %zmm14,%zmm2,%zmm15
 1cd:	62 c1 fd 48 28 c3    	vmovapd %zmm11,%zmm16
 1d3:	62 c2 e5 48 7f c6    	vpermt2pd %zmm14,%zmm3,%zmm16
 1d9:	62 52 dd 48 7f de    	vpermt2pd %zmm14,%zmm4,%zmm11
 1df:	62 11 fd 48 10 34 26 	vmovupd (%r14,%r12,1),%zmm14
 1e6:	62 81 fd 28 10 4c 26 	vmovupd 0x40(%r14,%r12,1),%ymm17
 1ed:	02 
 1ee:	62 c1 fd 48 28 d6    	vmovapd %zmm14,%zmm18
 1f4:	62 a2 ed 48 7f d1    	vpermt2pd %zmm17,%zmm2,%zmm18
 1fa:	62 c1 fd 48 28 de    	vmovapd %zmm14,%zmm19
 200:	62 a2 e5 48 7f d9    	vpermt2pd %zmm17,%zmm3,%zmm19
 206:	62 32 dd 48 7f f1    	vpermt2pd %zmm17,%zmm4,%zmm14
 20c:	62 a1 fd 48 10 0c 23 	vmovupd (%rbx,%r12,1),%zmm17
 213:	62 a1 fd 28 10 64 23 	vmovupd 0x40(%rbx,%r12,1),%ymm20
 21a:	02 
 21b:	62 a1 fd 48 28 e9    	vmovapd %zmm17,%zmm21
 221:	62 a2 ed 48 7f ec    	vpermt2pd %zmm20,%zmm2,%zmm21
 227:	62 a1 fd 48 28 f1    	vmovapd %zmm17,%zmm22
 22d:	62 a2 e5 48 7f f4    	vpermt2pd %zmm20,%zmm3,%zmm22
 233:	62 a2 dd 48 7f cc    	vpermt2pd %zmm20,%zmm4,%zmm17
 239:	62 c2 bd 28 b8 d4    	vfmadd231pd %ymm12,%ymm8,%ymm18
 23f:	62 c2 b5 28 b8 ef    	vfmadd231pd %ymm15,%ymm9,%ymm21
 245:	62 31 ed 20 5c e5    	vsubpd %ymm21,%ymm18,%ymm12
 24b:	62 c2 bd 28 b8 dd    	vfmadd231pd %ymm13,%ymm8,%ymm19
 251:	62 a2 b5 28 b8 f0    	vfmadd231pd %ymm16,%ymm9,%ymm22
 257:	62 31 e5 20 5c ee    	vsubpd %ymm22,%ymm19,%ymm13
 25d:	c4 42 bd b8 f2       	vfmadd231pd %ymm10,%ymm8,%ymm14
 262:	62 c2 b5 28 b8 cb    	vfmadd231pd %ymm11,%ymm9,%ymm17
 268:	62 31 8d 28 5c c1    	vsubpd %ymm17,%ymm14,%ymm8
 26e:	62 53 9d 48 1a cd 01 	vinsertf64x4 $0x1,%ymm13,%zmm12,%zmm9
 275:	62 51 fd 48 28 d1    	vmovapd %zmm9,%zmm10
 27b:	62 52 cd 48 7f c8    	vpermt2pd %zmm8,%zmm6,%zmm9
 281:	62 11 fd 48 11 0c 27 	vmovupd %zmm9,(%r15,%r12,1)
 288:	62 52 d5 48 7f d0    	vpermt2pd %zmm8,%zmm5,%zmm10
 28e:	c4 01 7d 11 54 27 40 	vmovupd %ymm10,0x40(%r15,%r12,1)
 295:	49 83 c5 20          	add    $0x20,%r13
 299:	49 83 c4 60          	add    $0x60,%r12
 29d:	49 81 fd 00 01 00 00 	cmp    $0x100,%r13
 2a4:	0f 85 26 fe ff ff    	jne    d0 <add_subtract_fusion.1+0xd0>
 2aa:	31 c0                	xor    %eax,%eax
 2ac:	5b                   	pop    %rbx
 2ad:	41 5c                	pop    %r12
 2af:	41 5d                	pop    %r13
 2b1:	41 5e                	pop    %r14
 2b3:	41 5f                	pop    %r15
 2b5:	5d                   	pop    %rbp
 2b6:	c5 f8 77             	vzeroupper
 2b9:	c3                   	ret
