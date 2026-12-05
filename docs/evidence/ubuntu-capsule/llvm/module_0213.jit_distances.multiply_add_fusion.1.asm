
/home/ubuntu/HPX_LOCO_2/htmr-oracle/capsule-xla/module_0213.jit_distances.obj-file.multiply_add_fusion.1_kernel_module.o:     file format elf64-x86-64


Disassembly of section .ltext:

0000000000000000 <multiply_add_fusion.1>:
   0:	55                   	push   %rbp
   1:	48 89 e5             	mov    %rsp,%rbp
   4:	48 8b 77 18          	mov    0x18(%rdi),%rsi
   8:	48 8b 06             	mov    (%rsi),%rax
   b:	48 8b 4e 10          	mov    0x10(%rsi),%rcx
   f:	48 8b 56 20          	mov    0x20(%rsi),%rdx
  13:	48 8b 76 30          	mov    0x30(%rsi),%rsi
  17:	45 31 c0             	xor    %r8d,%r8d
  1a:	48 bf 00 00 00 00 00 	movabs $0x0,%rdi
  21:	00 00 00 
  24:	c4 e2 7d 19 07       	vbroadcastsd (%rdi),%ymm0
  29:	c5 f1 57 c9          	vxorpd %xmm1,%xmm1,%xmm1
  2d:	49 b9 00 00 00 00 00 	movabs $0x0,%r9
  34:	00 00 00 
  37:	c4 c2 7d 19 11       	vbroadcastsd (%r9),%ymm2
  3c:	49 ba 00 00 00 00 00 	movabs $0x0,%r10
  43:	00 00 00 
  46:	c4 c1 7d 28 1a       	vmovapd (%r10),%ymm3
  4b:	49 ba 00 00 00 00 00 	movabs $0x0,%r10
  52:	00 00 00 
  55:	c4 c1 7d 28 22       	vmovapd (%r10),%ymm4
  5a:	49 ba 00 00 00 00 00 	movabs $0x0,%r10
  61:	00 00 00 
  64:	c4 c1 7d 28 2a       	vmovapd (%r10),%ymm5
  69:	49 ba 00 00 00 00 00 	movabs $0x0,%r10
  70:	00 00 00 
  73:	c4 c1 7d 28 32       	vmovapd (%r10),%ymm6
  78:	49 ba 00 00 00 00 00 	movabs $0x0,%r10
  7f:	00 00 00 
  82:	62 d1 fd 48 28 3a    	vmovapd (%r10),%zmm7
  88:	45 31 d2             	xor    %r10d,%r10d
  8b:	0f 1f 44 00 00       	nopl   0x0(%rax,%rax,1)
  90:	62 b1 fd 28 c2 0c d2 	vcmpltpd (%rdx,%r10,8),%ymm0,%k1
  97:	01 
  98:	c4 21 7d 10 04 d1    	vmovupd (%rcx,%r10,8),%ymm8
  9e:	c5 3d 5f c9          	vmaxpd %ymm1,%ymm8,%ymm9
  a2:	62 d1 bd 28 c2 d0 03 	vcmpunordpd %ymm8,%ymm8,%k2
  a9:	62 51 fd 2a 28 c8    	vmovapd %ymm8,%ymm9{%k2}
  af:	62 51 ed a9 5d c1    	vminpd %ymm9,%ymm2,%ymm8{%k1}{z}
  b5:	62 31 fd 48 10 0c 00 	vmovupd (%rax,%r8,1),%zmm9
  bc:	c4 21 7d 10 54 00 40 	vmovupd 0x40(%rax,%r8,1),%ymm10
  c3:	62 51 fd 48 28 d9    	vmovapd %zmm9,%zmm11
  c9:	62 52 e5 48 7f da    	vpermt2pd %zmm10,%zmm3,%zmm11
  cf:	62 51 fd 48 28 e1    	vmovapd %zmm9,%zmm12
  d5:	62 52 dd 48 7f e2    	vpermt2pd %zmm10,%zmm4,%zmm12
  db:	62 52 d5 48 7f ca    	vpermt2pd %zmm10,%zmm5,%zmm9
  e1:	62 31 fd 48 10 14 06 	vmovupd (%rsi,%r8,1),%zmm10
  e8:	c4 21 7d 10 6c 06 40 	vmovupd 0x40(%rsi,%r8,1),%ymm13
  ef:	62 51 fd 48 28 f2    	vmovapd %zmm10,%zmm14
  f5:	62 52 e5 48 7f f5    	vpermt2pd %zmm13,%zmm3,%zmm14
  fb:	62 51 fd 48 28 fa    	vmovapd %zmm10,%zmm15
 101:	62 52 dd 48 7f fd    	vpermt2pd %zmm13,%zmm4,%zmm15
 107:	c4 42 bd b8 f3       	vfmadd231pd %ymm11,%ymm8,%ymm14
 10c:	c4 42 bd b8 fc       	vfmadd231pd %ymm12,%ymm8,%ymm15
 111:	c4 41 3d 59 c1       	vmulpd %ymm9,%ymm8,%ymm8
 116:	62 53 8d 48 1a cf 01 	vinsertf64x4 $0x1,%ymm15,%zmm14,%zmm9
 11d:	62 52 d5 48 7f d5    	vpermt2pd %zmm13,%zmm5,%zmm10
 123:	62 51 ad 48 58 c0    	vaddpd %zmm8,%zmm10,%zmm8
 129:	62 51 fd 48 28 d1    	vmovapd %zmm9,%zmm10
 12f:	62 52 c5 48 7f c8    	vpermt2pd %zmm8,%zmm7,%zmm9
 135:	62 31 fd 48 11 0c 00 	vmovupd %zmm9,(%rax,%r8,1)
 13c:	62 52 cd 48 7f d0    	vpermt2pd %zmm8,%zmm6,%zmm10
 142:	c4 21 7d 11 54 00 40 	vmovupd %ymm10,0x40(%rax,%r8,1)
 149:	49 83 c2 04          	add    $0x4,%r10
 14d:	49 83 c0 60          	add    $0x60,%r8
 151:	49 81 fa 20 02 00 00 	cmp    $0x220,%r10
 158:	0f 85 32 ff ff ff    	jne    90 <multiply_add_fusion.1+0x90>
 15e:	45 31 c0             	xor    %r8d,%r8d
 161:	c5 f9 57 c0          	vxorpd %xmm0,%xmm0,%xmm0
 165:	c4 c1 7b 10 09       	vmovsd (%r9),%xmm1
 16a:	c5 fb 10 17          	vmovsd (%rdi),%xmm2
 16e:	31 ff                	xor    %edi,%edi
 170:	c5 fb 10 9c f9 00 11 	vmovsd 0x1100(%rcx,%rdi,8),%xmm3
 177:	00 00 
 179:	62 f1 e7 08 c2 cb 03 	vcmpunordsd %xmm3,%xmm3,%k1
 180:	c5 e3 5f e0          	vmaxsd %xmm0,%xmm3,%xmm4
 184:	62 f1 df 09 10 e3    	vmovsd %xmm3,%xmm4,%xmm4{%k1}
 18a:	c5 f3 5d dc          	vminsd %xmm4,%xmm1,%xmm3
 18e:	62 f1 ef 08 c2 8c fa 	vcmpltsd 0x1100(%rdx,%rdi,8),%xmm2,%k1
 195:	00 11 00 00 01 
 19a:	62 f1 e7 89 10 db    	vmovsd %xmm3,%xmm3,%xmm3{%k1}{z}
 1a0:	c4 a1 7b 10 a4 00 00 	vmovsd 0x3300(%rax,%r8,1),%xmm4
 1a7:	33 00 00 
 1aa:	c4 a1 7b 10 ac 00 08 	vmovsd 0x3308(%rax,%r8,1),%xmm5
 1b1:	33 00 00 
 1b4:	c4 a2 e1 a9 a4 06 00 	vfmadd213sd 0x3300(%rsi,%r8,1),%xmm3,%xmm4
 1bb:	33 00 00 
 1be:	c4 a1 7b 11 a4 00 00 	vmovsd %xmm4,0x3300(%rax,%r8,1)
 1c5:	33 00 00 
 1c8:	c4 a2 e1 a9 ac 06 08 	vfmadd213sd 0x3308(%rsi,%r8,1),%xmm3,%xmm5
 1cf:	33 00 00 
 1d2:	c4 a1 7b 11 ac 00 08 	vmovsd %xmm5,0x3308(%rax,%r8,1)
 1d9:	33 00 00 
 1dc:	c4 a1 7b 10 a4 00 10 	vmovsd 0x3310(%rax,%r8,1),%xmm4
 1e3:	33 00 00 
 1e6:	c4 a2 e1 a9 a4 06 10 	vfmadd213sd 0x3310(%rsi,%r8,1),%xmm3,%xmm4
 1ed:	33 00 00 
 1f0:	c4 a1 7b 11 a4 00 10 	vmovsd %xmm4,0x3310(%rax,%r8,1)
 1f7:	33 00 00 
 1fa:	48 ff c7             	inc    %rdi
 1fd:	49 83 c0 18          	add    $0x18,%r8
 201:	48 83 ff 01          	cmp    $0x1,%rdi
 205:	0f 85 65 ff ff ff    	jne    170 <multiply_add_fusion.1+0x170>
 20b:	31 c0                	xor    %eax,%eax
 20d:	5d                   	pop    %rbp
 20e:	c5 f8 77             	vzeroupper
 211:	c3                   	ret
