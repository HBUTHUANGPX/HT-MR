
/home/ubuntu/HPX_LOCO_2/htmr-oracle/capsule-xla/module_0213.jit_distances.obj-file.select_divide_fusion.2_kernel_module.o:     file format elf64-x86-64


Disassembly of section .ltext:

0000000000000000 <select_divide_fusion.2>:
   0:	55                   	push   %rbp
   1:	48 89 e5             	mov    %rsp,%rbp
   4:	48 8b 47 18          	mov    0x18(%rdi),%rax
   8:	48 8b 10             	mov    (%rax),%rdx
   b:	48 8b 78 10          	mov    0x10(%rax),%rdi
   f:	4c 8b 48 20          	mov    0x20(%rax),%r9
  13:	48 8b 48 30          	mov    0x30(%rax),%rcx
  17:	48 8b 70 40          	mov    0x40(%rax),%rsi
  1b:	48 8b 40 50          	mov    0x50(%rax),%rax
  1f:	45 31 d2             	xor    %r10d,%r10d
  22:	49 b8 00 00 00 00 00 	movabs $0x0,%r8
  29:	00 00 00 
  2c:	c4 c2 7d 19 00       	vbroadcastsd (%r8),%ymm0
  31:	66 66 66 66 66 66 2e 	data16 data16 data16 data16 data16 cs nopw 0x0(%rax,%rax,1)
  38:	0f 1f 84 00 00 00 00 
  3f:	00 
  40:	c4 81 7d 10 0c 11    	vmovupd (%r9,%r10,1),%ymm1
  46:	c4 81 7d 10 54 11 20 	vmovupd 0x20(%r9,%r10,1),%ymm2
  4d:	c4 81 7d 10 5c 11 40 	vmovupd 0x40(%r9,%r10,1),%ymm3
  54:	c5 f5 59 e1          	vmulpd %ymm1,%ymm1,%ymm4
  58:	c4 a1 7d 10 2c 17    	vmovupd (%rdi,%r10,1),%ymm5
  5e:	c4 a1 7d 10 74 17 20 	vmovupd 0x20(%rdi,%r10,1),%ymm6
  65:	c4 a1 7d 10 7c 17 40 	vmovupd 0x40(%rdi,%r10,1),%ymm7
  6c:	c4 21 55 59 04 12    	vmulpd (%rdx,%r10,1),%ymm5,%ymm8
  72:	c4 a2 d5 ba 24 16    	vfmsub231pd (%rsi,%r10,1),%ymm5,%ymm4
  78:	62 f1 fd 28 c2 cc 01 	vcmpltpd %ymm4,%ymm0,%k1
  7f:	c4 22 f5 ba 04 11    	vfmsub231pd (%rcx,%r10,1),%ymm1,%ymm8
  85:	62 71 bd 29 5e c4    	vdivpd %ymm4,%ymm8,%ymm8{%k1}
  8b:	c4 21 7d 11 04 10    	vmovupd %ymm8,(%rax,%r10,1)
  91:	c5 ed 59 ca          	vmulpd %ymm2,%ymm2,%ymm1
  95:	c4 a1 4d 59 64 12 20 	vmulpd 0x20(%rdx,%r10,1),%ymm6,%ymm4
  9c:	c4 a2 cd ba 4c 16 20 	vfmsub231pd 0x20(%rsi,%r10,1),%ymm6,%ymm1
  a3:	c4 a2 ed ba 64 11 20 	vfmsub231pd 0x20(%rcx,%r10,1),%ymm2,%ymm4
  aa:	62 f1 fd 28 c2 c9 01 	vcmpltpd %ymm1,%ymm0,%k1
  b1:	62 f1 dd 29 5e e1    	vdivpd %ymm1,%ymm4,%ymm4{%k1}
  b7:	c4 a1 7d 11 64 10 20 	vmovupd %ymm4,0x20(%rax,%r10,1)
  be:	c4 a1 45 59 4c 12 40 	vmulpd 0x40(%rdx,%r10,1),%ymm7,%ymm1
  c5:	c5 e5 59 d3          	vmulpd %ymm3,%ymm3,%ymm2
  c9:	c4 a2 c5 ba 54 16 40 	vfmsub231pd 0x40(%rsi,%r10,1),%ymm7,%ymm2
  d0:	62 f1 fd 28 c2 ca 01 	vcmpltpd %ymm2,%ymm0,%k1
  d7:	c4 a2 e5 ba 4c 11 40 	vfmsub231pd 0x40(%rcx,%r10,1),%ymm3,%ymm1
  de:	62 f1 f5 29 5e ca    	vdivpd %ymm2,%ymm1,%ymm1{%k1}
  e4:	c4 a1 7d 11 4c 10 40 	vmovupd %ymm1,0x40(%rax,%r10,1)
  eb:	c4 81 7d 10 4c 11 60 	vmovupd 0x60(%r9,%r10,1),%ymm1
  f2:	c4 a1 7d 10 54 17 60 	vmovupd 0x60(%rdi,%r10,1),%ymm2
  f9:	c5 f5 59 d9          	vmulpd %ymm1,%ymm1,%ymm3
  fd:	c4 a1 6d 59 64 12 60 	vmulpd 0x60(%rdx,%r10,1),%ymm2,%ymm4
 104:	c4 a2 ed ba 5c 16 60 	vfmsub231pd 0x60(%rsi,%r10,1),%ymm2,%ymm3
 10b:	c4 a2 f5 ba 64 11 60 	vfmsub231pd 0x60(%rcx,%r10,1),%ymm1,%ymm4
 112:	62 f1 fd 28 c2 cb 01 	vcmpltpd %ymm3,%ymm0,%k1
 119:	62 f1 dd 29 5e e3    	vdivpd %ymm3,%ymm4,%ymm4{%k1}
 11f:	c4 a1 7d 11 64 10 60 	vmovupd %ymm4,0x60(%rax,%r10,1)
 126:	49 83 ea 80          	sub    $0xffffffffffffff80,%r10
 12a:	49 81 fa 00 11 00 00 	cmp    $0x1100,%r10
 131:	0f 85 09 ff ff ff    	jne    40 <select_divide_fusion.2+0x40>
 137:	c4 c1 7b 10 81 00 11 	vmovsd 0x1100(%r9),%xmm0
 13e:	00 00 
 140:	c5 fb 10 8f 00 11 00 	vmovsd 0x1100(%rdi),%xmm1
 147:	00 
 148:	c5 fb 59 d0          	vmulsd %xmm0,%xmm0,%xmm2
 14c:	c5 f3 59 9a 00 11 00 	vmulsd 0x1100(%rdx),%xmm1,%xmm3
 153:	00 
 154:	c4 e2 f1 bb 96 00 11 	vfmsub231sd 0x1100(%rsi),%xmm1,%xmm2
 15b:	00 00 
 15d:	c4 e2 f9 bb 99 00 11 	vfmsub231sd 0x1100(%rcx),%xmm0,%xmm3
 164:	00 00 
 166:	62 d1 ef 08 c2 08 0e 	vcmpgtsd (%r8),%xmm2,%k1
 16d:	48 b9 00 00 00 00 00 	movabs $0x0,%rcx
 174:	00 00 00 
 177:	c5 fb 10 01          	vmovsd (%rcx),%xmm0
 17b:	62 f1 ff 09 10 c2    	vmovsd %xmm2,%xmm0,%xmm0{%k1}
 181:	c5 e3 5e c0          	vdivsd %xmm0,%xmm3,%xmm0
 185:	c5 fb 11 80 00 11 00 	vmovsd %xmm0,0x1100(%rax)
 18c:	00 
 18d:	31 c0                	xor    %eax,%eax
 18f:	5d                   	pop    %rbp
 190:	c5 f8 77             	vzeroupper
 193:	c3                   	ret
