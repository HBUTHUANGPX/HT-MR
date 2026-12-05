
/home/ubuntu/HPX_LOCO_2/htmr-oracle/capsule-xla/module_0213.jit_distances.obj-file.select_divide_fusion_kernel_module.o:     file format elf64-x86-64


Disassembly of section .ltext:

0000000000000000 <select_divide_fusion>:
   0:	55                   	push   %rbp
   1:	48 89 e5             	mov    %rsp,%rbp
   4:	48 8b 57 18          	mov    0x18(%rdi),%rdx
   8:	48 8b 3a             	mov    (%rdx),%rdi
   b:	48 8b 42 10          	mov    0x10(%rdx),%rax
   f:	4c 8b 4a 20          	mov    0x20(%rdx),%r9
  13:	48 8b 4a 30          	mov    0x30(%rdx),%rcx
  17:	48 8b 72 40          	mov    0x40(%rdx),%rsi
  1b:	4c 8b 52 50          	mov    0x50(%rdx),%r10
  1f:	45 31 db             	xor    %r11d,%r11d
  22:	48 ba 00 00 00 00 00 	movabs $0x0,%rdx
  29:	00 00 00 
  2c:	c4 e2 7d 19 02       	vbroadcastsd (%rdx),%ymm0
  31:	c5 f1 57 c9          	vxorpd %xmm1,%xmm1,%xmm1
  35:	49 b8 00 00 00 00 00 	movabs $0x0,%r8
  3c:	00 00 00 
  3f:	c4 c2 7d 19 10       	vbroadcastsd (%r8),%ymm2
  44:	66 66 66 2e 0f 1f 84 	data16 data16 cs nopw 0x0(%rax,%rax,1)
  4b:	00 00 00 00 00 
  50:	c4 81 7d 10 1c 19    	vmovupd (%r9,%r11,1),%ymm3
  56:	c4 81 7d 10 64 19 20 	vmovupd 0x20(%r9,%r11,1),%ymm4
  5d:	c5 e5 59 eb          	vmulpd %ymm3,%ymm3,%ymm5
  61:	c4 81 7d 10 34 1a    	vmovupd (%r10,%r11,1),%ymm6
  67:	c4 81 7d 10 7c 1a 20 	vmovupd 0x20(%r10,%r11,1),%ymm7
  6e:	c4 21 7d 10 04 1f    	vmovupd (%rdi,%r11,1),%ymm8
  74:	c4 21 7d 10 4c 1f 20 	vmovupd 0x20(%rdi,%r11,1),%ymm9
  7b:	c4 c2 cd ba e8       	vfmsub231pd %ymm8,%ymm6,%ymm5
  80:	62 f1 fd 28 c2 cd 01 	vcmpltpd %ymm5,%ymm0,%k1
  87:	c4 a1 7d 10 2c 1e    	vmovupd (%rsi,%r11,1),%ymm5
  8d:	c4 21 7d 10 54 1e 20 	vmovupd 0x20(%rsi,%r11,1),%ymm10
  94:	c5 55 5f d9          	vmaxpd %ymm1,%ymm5,%ymm11
  98:	62 f1 d5 28 c2 d5 03 	vcmpunordpd %ymm5,%ymm5,%k2
  9f:	62 71 fd 2a 28 dd    	vmovapd %ymm5,%ymm11{%k2}
  a5:	62 d1 ed a9 5d eb    	vminpd %ymm11,%ymm2,%ymm5{%k1}{z}
  ab:	c4 21 7d 10 1c 19    	vmovupd (%rcx,%r11,1),%ymm11
  b1:	c4 21 7d 10 64 19 20 	vmovupd 0x20(%rcx,%r11,1),%ymm12
  b8:	c5 25 5f e9          	vmaxpd %ymm1,%ymm11,%ymm13
  bc:	62 d1 a5 28 c2 cb 03 	vcmpunordpd %ymm11,%ymm11,%k1
  c3:	62 51 fd 29 28 eb    	vmovapd %ymm11,%ymm13{%k1}
  c9:	c4 41 6d 5d dd       	vminpd %ymm13,%ymm2,%ymm11
  ce:	62 f1 fd 28 c2 ce 01 	vcmpltpd %ymm6,%ymm0,%k1
  d5:	62 d1 fd 28 c2 d0 01 	vcmpltpd %ymm8,%ymm0,%k2
  dc:	62 71 fd 2a 28 dd    	vmovapd %ymm5,%ymm11{%k2}
  e2:	62 d1 fd a9 28 eb    	vmovapd %ymm11,%ymm5{%k1}{z}
  e8:	c4 a2 e5 a8 2c 18    	vfmadd213pd (%rax,%r11,1),%ymm3,%ymm5
  ee:	62 d1 d5 2a 5e e8    	vdivpd %ymm8,%ymm5,%ymm5{%k2}
  f4:	c4 a1 7d 11 2c 18    	vmovupd %ymm5,(%rax,%r11,1)
  fa:	c5 dd 59 dc          	vmulpd %ymm4,%ymm4,%ymm3
  fe:	c4 c2 c5 ba d9       	vfmsub231pd %ymm9,%ymm7,%ymm3
 103:	62 f1 fd 28 c2 cb 01 	vcmpltpd %ymm3,%ymm0,%k1
 10a:	c5 ad 5f d9          	vmaxpd %ymm1,%ymm10,%ymm3
 10e:	62 d1 ad 28 c2 d2 03 	vcmpunordpd %ymm10,%ymm10,%k2
 115:	62 d1 fd 2a 28 da    	vmovapd %ymm10,%ymm3{%k2}
 11b:	62 f1 ed a9 5d db    	vminpd %ymm3,%ymm2,%ymm3{%k1}{z}
 121:	c5 9d 5f e9          	vmaxpd %ymm1,%ymm12,%ymm5
 125:	62 d1 9d 28 c2 cc 03 	vcmpunordpd %ymm12,%ymm12,%k1
 12c:	62 d1 fd 29 28 ec    	vmovapd %ymm12,%ymm5{%k1}
 132:	c5 ed 5d ed          	vminpd %ymm5,%ymm2,%ymm5
 136:	62 f1 fd 28 c2 cf 01 	vcmpltpd %ymm7,%ymm0,%k1
 13d:	62 d1 fd 28 c2 d1 01 	vcmpltpd %ymm9,%ymm0,%k2
 144:	62 f1 fd 2a 28 eb    	vmovapd %ymm3,%ymm5{%k2}
 14a:	62 f1 fd a9 28 dd    	vmovapd %ymm5,%ymm3{%k1}{z}
 150:	c4 a2 dd a8 5c 18 20 	vfmadd213pd 0x20(%rax,%r11,1),%ymm4,%ymm3
 157:	62 d1 e5 2a 5e d9    	vdivpd %ymm9,%ymm3,%ymm3{%k2}
 15d:	c4 a1 7d 11 5c 18 20 	vmovupd %ymm3,0x20(%rax,%r11,1)
 164:	49 83 c3 40          	add    $0x40,%r11
 168:	49 81 fb 00 11 00 00 	cmp    $0x1100,%r11
 16f:	0f 85 db fe ff ff    	jne    50 <select_divide_fusion+0x50>
 175:	c4 c1 7b 10 82 00 11 	vmovsd 0x1100(%r10),%xmm0
 17c:	00 00 
 17e:	c5 fb 10 8f 00 11 00 	vmovsd 0x1100(%rdi),%xmm1
 185:	00 
 186:	c4 c1 7b 10 91 00 11 	vmovsd 0x1100(%r9),%xmm2
 18d:	00 00 
 18f:	c5 eb 59 da          	vmulsd %xmm2,%xmm2,%xmm3
 193:	c4 e2 f9 bb d9       	vfmsub231sd %xmm1,%xmm0,%xmm3
 198:	c5 fb 10 a6 00 11 00 	vmovsd 0x1100(%rsi),%xmm4
 19f:	00 
 1a0:	c5 d1 57 ed          	vxorpd %xmm5,%xmm5,%xmm5
 1a4:	c5 db 5f f5          	vmaxsd %xmm5,%xmm4,%xmm6
 1a8:	62 f1 df 08 c2 cc 03 	vcmpunordsd %xmm4,%xmm4,%k1
 1af:	62 f1 cf 09 10 f4    	vmovsd %xmm4,%xmm6,%xmm6{%k1}
 1b5:	c4 c1 7b 10 20       	vmovsd (%r8),%xmm4
 1ba:	c5 db 5d f6          	vminsd %xmm6,%xmm4,%xmm6
 1be:	c5 fb 10 b9 00 11 00 	vmovsd 0x1100(%rcx),%xmm7
 1c5:	00 
 1c6:	c5 7b 10 02          	vmovsd (%rdx),%xmm8
 1ca:	62 f1 bf 08 c2 cb 01 	vcmpltsd %xmm3,%xmm8,%k1
 1d1:	62 f1 cf 89 10 de    	vmovsd %xmm6,%xmm6,%xmm3{%k1}{z}
 1d7:	c5 c3 5f ed          	vmaxsd %xmm5,%xmm7,%xmm5
 1db:	62 f1 c7 08 c2 cf 03 	vcmpunordsd %xmm7,%xmm7,%k1
 1e2:	62 f1 d7 09 10 ef    	vmovsd %xmm7,%xmm5,%xmm5{%k1}
 1e8:	c4 c1 79 2e c8       	vucomisd %xmm8,%xmm1
 1ed:	0f 97 c1             	seta   %cl
 1f0:	c5 db 5d ed          	vminsd %xmm5,%xmm4,%xmm5
 1f4:	c5 fb 92 c9          	kmovd  %ecx,%k1
 1f8:	62 f1 d7 09 10 eb    	vmovsd %xmm3,%xmm5,%xmm5{%k1}
 1fe:	62 f1 bf 08 c2 d0 01 	vcmpltsd %xmm0,%xmm8,%k2
 205:	62 f1 d7 8a 10 c5    	vmovsd %xmm5,%xmm5,%xmm0{%k2}{z}
 20b:	c4 e2 e9 a9 80 00 11 	vfmadd213sd 0x1100(%rax),%xmm2,%xmm0
 212:	00 00 
 214:	62 f1 df 09 10 e1    	vmovsd %xmm1,%xmm4,%xmm4{%k1}
 21a:	c5 fb 5e c4          	vdivsd %xmm4,%xmm0,%xmm0
 21e:	c5 fb 11 80 00 11 00 	vmovsd %xmm0,0x1100(%rax)
 225:	00 
 226:	31 c0                	xor    %eax,%eax
 228:	5d                   	pop    %rbp
 229:	c5 f8 77             	vzeroupper
 22c:	c3                   	ret
