
/home/ubuntu/HPX_LOCO_2/htmr-oracle/capsule-xla/module_0213.jit_distances.obj-file.subtract_divide_fusion_kernel_module.o:     file format elf64-x86-64


Disassembly of section .ltext:

0000000000000000 <subtract_divide_fusion>:
   0:	55                   	push   %rbp
   1:	48 89 e5             	mov    %rsp,%rbp
   4:	48 8b 77 18          	mov    0x18(%rdi),%rsi
   8:	48 8b 06             	mov    (%rsi),%rax
   b:	48 8b 4e 10          	mov    0x10(%rsi),%rcx
   f:	4c 8b 46 20          	mov    0x20(%rsi),%r8
  13:	48 8b 56 30          	mov    0x30(%rsi),%rdx
  17:	48 8b 76 40          	mov    0x40(%rsi),%rsi
  1b:	45 31 d2             	xor    %r10d,%r10d
  1e:	48 bf 00 00 00 00 00 	movabs $0x0,%rdi
  25:	00 00 00 
  28:	c4 e2 7d 19 07       	vbroadcastsd (%rdi),%ymm0
  2d:	c5 f1 57 c9          	vxorpd %xmm1,%xmm1,%xmm1
  31:	49 b9 00 00 00 00 00 	movabs $0x0,%r9
  38:	00 00 00 
  3b:	c4 c2 7d 19 11       	vbroadcastsd (%r9),%ymm2
  40:	62 b1 fd 28 c2 0c 16 	vcmpltpd (%rsi,%r10,1),%ymm0,%k1
  47:	01 
  48:	c4 81 7d 10 1c 10    	vmovupd (%r8,%r10,1),%ymm3
  4e:	c4 81 7d 10 64 10 20 	vmovupd 0x20(%r8,%r10,1),%ymm4
  55:	c5 e5 5f e9          	vmaxpd %ymm1,%ymm3,%ymm5
  59:	62 f1 e5 28 c2 d3 03 	vcmpunordpd %ymm3,%ymm3,%k2
  60:	62 f1 fd 2a 28 eb    	vmovapd %ymm3,%ymm5{%k2}
  66:	62 f1 ed a9 5d dd    	vminpd %ymm5,%ymm2,%ymm3{%k1}{z}
  6c:	c4 a1 7d 10 2c 12    	vmovupd (%rdx,%r10,1),%ymm5
  72:	c4 a1 7d 10 74 12 20 	vmovupd 0x20(%rdx,%r10,1),%ymm6
  79:	62 f1 fd 28 c2 cd 01 	vcmpltpd %ymm5,%ymm0,%k1
  80:	c4 a1 7d 10 3c 11    	vmovupd (%rcx,%r10,1),%ymm7
  86:	c4 a2 e5 aa 3c 10    	vfmsub213pd (%rax,%r10,1),%ymm3,%ymm7
  8c:	c4 a1 7d 10 5c 11 20 	vmovupd 0x20(%rcx,%r10,1),%ymm3
  93:	62 f1 c5 29 5e fd    	vdivpd %ymm5,%ymm7,%ymm7{%k1}
  99:	c4 a1 7d 11 3c 10    	vmovupd %ymm7,(%rax,%r10,1)
  9f:	62 b1 fd 28 c2 4c 16 	vcmpltpd 0x20(%rsi,%r10,1),%ymm0,%k1
  a6:	01 01 
  a8:	c5 dd 5f e9          	vmaxpd %ymm1,%ymm4,%ymm5
  ac:	62 f1 dd 28 c2 d4 03 	vcmpunordpd %ymm4,%ymm4,%k2
  b3:	62 f1 fd 2a 28 ec    	vmovapd %ymm4,%ymm5{%k2}
  b9:	62 f1 ed a9 5d e5    	vminpd %ymm5,%ymm2,%ymm4{%k1}{z}
  bf:	c4 a2 e5 aa 64 10 20 	vfmsub213pd 0x20(%rax,%r10,1),%ymm3,%ymm4
  c6:	62 f1 fd 28 c2 ce 01 	vcmpltpd %ymm6,%ymm0,%k1
  cd:	62 f1 dd 29 5e e6    	vdivpd %ymm6,%ymm4,%ymm4{%k1}
  d3:	c4 a1 7d 11 64 10 20 	vmovupd %ymm4,0x20(%rax,%r10,1)
  da:	49 83 c2 40          	add    $0x40,%r10
  de:	49 81 fa 00 11 00 00 	cmp    $0x1100,%r10
  e5:	0f 85 55 ff ff ff    	jne    40 <subtract_divide_fusion+0x40>
  eb:	c4 c1 7b 10 80 00 11 	vmovsd 0x1100(%r8),%xmm0
  f2:	00 00 
  f4:	c5 f1 57 c9          	vxorpd %xmm1,%xmm1,%xmm1
  f8:	c5 fb 5f c9          	vmaxsd %xmm1,%xmm0,%xmm1
  fc:	62 f1 ff 08 c2 c8 03 	vcmpunordsd %xmm0,%xmm0,%k1
 103:	62 f1 f7 09 10 c8    	vmovsd %xmm0,%xmm1,%xmm1{%k1}
 109:	c4 c1 7b 10 01       	vmovsd (%r9),%xmm0
 10e:	c5 fb 10 17          	vmovsd (%rdi),%xmm2
 112:	62 f1 ef 08 c2 8e 00 	vcmpltsd 0x1100(%rsi),%xmm2,%k1
 119:	11 00 00 01 
 11d:	c5 fb 5d c9          	vminsd %xmm1,%xmm0,%xmm1
 121:	62 f1 f7 89 10 c9    	vmovsd %xmm1,%xmm1,%xmm1{%k1}{z}
 127:	c5 fb 10 99 00 11 00 	vmovsd 0x1100(%rcx),%xmm3
 12e:	00 
 12f:	c5 fb 10 a2 00 11 00 	vmovsd 0x1100(%rdx),%xmm4
 136:	00 
 137:	c4 e2 f1 ab 98 00 11 	vfmsub213sd 0x1100(%rax),%xmm1,%xmm3
 13e:	00 00 
 140:	62 f1 ef 08 c2 cc 01 	vcmpltsd %xmm4,%xmm2,%k1
 147:	62 f1 ff 09 10 c4    	vmovsd %xmm4,%xmm0,%xmm0{%k1}
 14d:	c5 e3 5e c0          	vdivsd %xmm0,%xmm3,%xmm0
 151:	c5 fb 11 80 00 11 00 	vmovsd %xmm0,0x1100(%rax)
 158:	00 
 159:	31 c0                	xor    %eax,%eax
 15b:	5d                   	pop    %rbp
 15c:	c5 f8 77             	vzeroupper
 15f:	c3                   	ret
