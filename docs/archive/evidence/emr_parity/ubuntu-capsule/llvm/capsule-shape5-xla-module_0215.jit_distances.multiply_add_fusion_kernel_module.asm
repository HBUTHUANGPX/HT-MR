
/home/ubuntu/HPX_LOCO_2/htmr-oracle/capsule-shape5-xla/module_0215.jit_distances.obj-file.multiply_add_fusion_kernel_module.o:     file format elf64-x86-64


Disassembly of section .ltext:

0000000000000000 <multiply_add_fusion>:
   0:	55                   	push   %rbp
   1:	48 89 e5             	mov    %rsp,%rbp
   4:	41 57                	push   %r15
   6:	41 56                	push   %r14
   8:	53                   	push   %rbx
   9:	4c 8b 5f 18          	mov    0x18(%rdi),%r11
   d:	49 8b 03             	mov    (%r11),%rax
  10:	49 8b 4b 10          	mov    0x10(%r11),%rcx
  14:	49 8b 53 20          	mov    0x20(%r11),%rdx
  18:	49 8b 73 30          	mov    0x30(%r11),%rsi
  1c:	49 8b 7b 40          	mov    0x40(%r11),%rdi
  20:	4d 8b 43 50          	mov    0x50(%r11),%r8
  24:	4d 8b 4b 60          	mov    0x60(%r11),%r9
  28:	4d 8b 53 70          	mov    0x70(%r11),%r10
  2c:	4d 8b 9b 80 00 00 00 	mov    0x80(%r11),%r11
  33:	bb 02 00 00 00       	mov    $0x2,%ebx
  38:	45 31 f6             	xor    %r14d,%r14d
  3b:	c5 f9 57 c0          	vxorpd %xmm0,%xmm0,%xmm0
  3f:	49 bf 00 00 00 00 00 	movabs $0x0,%r15
  46:	00 00 00 
  49:	c4 c1 7b 10 0f       	vmovsd (%r15),%xmm1
  4e:	49 bf 00 00 00 00 00 	movabs $0x0,%r15
  55:	00 00 00 
  58:	c4 c1 7b 10 17       	vmovsd (%r15),%xmm2
  5d:	0f 1f 00             	nopl   (%rax)
  60:	c4 81 7b 10 1c 30    	vmovsd (%r8,%r14,1),%xmm3
  66:	c4 81 7b 10 24 31    	vmovsd (%r9,%r14,1),%xmm4
  6c:	c4 81 7b 10 2c 32    	vmovsd (%r10,%r14,1),%xmm5
  72:	c5 e3 59 db          	vmulsd %xmm3,%xmm3,%xmm3
  76:	c4 e2 d9 bb dd       	vfmsub231sd %xmm5,%xmm4,%xmm3
  7b:	c4 a1 7b 10 34 37    	vmovsd (%rdi,%r14,1),%xmm6
  81:	62 f1 cf 08 c2 ce 03 	vcmpunordsd %xmm6,%xmm6,%k1
  88:	c5 cb 5f f8          	vmaxsd %xmm0,%xmm6,%xmm7
  8c:	62 f1 c7 09 10 fe    	vmovsd %xmm6,%xmm7,%xmm7{%k1}
  92:	c5 f3 5d f7          	vminsd %xmm7,%xmm1,%xmm6
  96:	c4 a1 7b 10 3c 36    	vmovsd (%rsi,%r14,1),%xmm7
  9c:	c5 f9 2e ea          	vucomisd %xmm2,%xmm5
  a0:	41 0f 97 c7          	seta   %r15b
  a4:	c4 c1 7b 92 cf       	kmovd  %r15d,%k1
  a9:	62 b1 ff 89 10 2c 32 	vmovsd (%rdx,%r14,1),%xmm5{%k1}{z}
  b0:	62 f1 d7 08 c2 d5 03 	vcmpunordsd %xmm5,%xmm5,%k2
  b7:	c5 53 5f c0          	vmaxsd %xmm0,%xmm5,%xmm8
  bb:	62 71 bf 0a 10 c5    	vmovsd %xmm5,%xmm8,%xmm8{%k2}
  c1:	c4 41 73 5d c0       	vminsd %xmm8,%xmm1,%xmm8
  c6:	62 f1 ef 08 c2 d3 01 	vcmpltsd %xmm3,%xmm2,%k2
  cd:	62 f1 cf 8a 10 de    	vmovsd %xmm6,%xmm6,%xmm3{%k2}{z}
  d3:	62 f1 c7 08 c2 d7 03 	vcmpunordsd %xmm7,%xmm7,%k2
  da:	c5 c3 5f f0          	vmaxsd %xmm0,%xmm7,%xmm6
  de:	62 f1 cf 0a 10 f7    	vmovsd %xmm7,%xmm6,%xmm6{%k2}
  e4:	c5 f3 5d f6          	vminsd %xmm6,%xmm1,%xmm6
  e8:	c4 a1 7b 10 3c 31    	vmovsd (%rcx,%r14,1),%xmm7
  ee:	62 f1 cf 09 10 f3    	vmovsd %xmm3,%xmm6,%xmm6{%k1}
  f4:	62 f1 c7 08 c2 cf 03 	vcmpunordsd %xmm7,%xmm7,%k1
  fb:	c5 c3 5f d8          	vmaxsd %xmm0,%xmm7,%xmm3
  ff:	62 f1 e7 09 10 df    	vmovsd %xmm7,%xmm3,%xmm3{%k1}
 105:	c5 f3 5d db          	vminsd %xmm3,%xmm1,%xmm3
 109:	62 d1 d7 08 c2 c8 04 	vcmpneqsd %xmm8,%xmm5,%k1
 110:	62 f1 cf 09 10 f3    	vmovsd %xmm3,%xmm6,%xmm6{%k1}
 116:	62 f1 ef 08 c2 cc 01 	vcmpltsd %xmm4,%xmm2,%k1
 11d:	62 f1 cf 89 10 de    	vmovsd %xmm6,%xmm6,%xmm3{%k1}{z}
 123:	c5 fb 10 64 d8 f0    	vmovsd -0x10(%rax,%rbx,8),%xmm4
 129:	c5 fb 10 6c d8 f8    	vmovsd -0x8(%rax,%rbx,8),%xmm5
 12f:	c4 c2 e1 a9 64 db f0 	vfmadd213sd -0x10(%r11,%rbx,8),%xmm3,%xmm4
 136:	c5 fb 11 64 d8 f0    	vmovsd %xmm4,-0x10(%rax,%rbx,8)
 13c:	c4 c2 e1 a9 6c db f8 	vfmadd213sd -0x8(%r11,%rbx,8),%xmm3,%xmm5
 143:	c5 fb 11 6c d8 f8    	vmovsd %xmm5,-0x8(%rax,%rbx,8)
 149:	c5 fb 10 24 d8       	vmovsd (%rax,%rbx,8),%xmm4
 14e:	c4 c2 e1 a9 24 db    	vfmadd213sd (%r11,%rbx,8),%xmm3,%xmm4
 154:	c5 fb 11 24 d8       	vmovsd %xmm4,(%rax,%rbx,8)
 159:	49 83 c6 08          	add    $0x8,%r14
 15d:	48 83 c3 03          	add    $0x3,%rbx
 161:	49 83 fe 28          	cmp    $0x28,%r14
 165:	0f 85 f5 fe ff ff    	jne    60 <multiply_add_fusion+0x60>
 16b:	31 c0                	xor    %eax,%eax
 16d:	5b                   	pop    %rbx
 16e:	41 5e                	pop    %r14
 170:	41 5f                	pop    %r15
 172:	5d                   	pop    %rbp
 173:	c3                   	ret
