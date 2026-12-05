
/home/ubuntu/HPX_LOCO_2/htmr-oracle/capsule-shape5-xla/module_0215.jit_distances.obj-file.sqrt_add_fusion_kernel_module.o:     file format elf64-x86-64


Disassembly of section .ltext:

0000000000000000 <sqrt_add_fusion>:
   0:	55                   	push   %rbp
   1:	48 89 e5             	mov    %rsp,%rbp
   4:	48 8b 77 18          	mov    0x18(%rdi),%rsi
   8:	48 8b 06             	mov    (%rsi),%rax
   b:	48 8b 4e 10          	mov    0x10(%rsi),%rcx
   f:	48 8b 56 20          	mov    0x20(%rsi),%rdx
  13:	48 8b 76 30          	mov    0x30(%rsi),%rsi
  17:	31 ff                	xor    %edi,%edi
  19:	49 b8 00 00 00 00 00 	movabs $0x0,%r8
  20:	00 00 00 
  23:	c4 c1 7b 10 00       	vmovsd (%r8),%xmm0
  28:	45 31 c0             	xor    %r8d,%r8d
  2b:	0f 1f 44 00 00       	nopl   0x0(%rax,%rax,1)
  30:	c5 fb 10 0c 39       	vmovsd (%rcx,%rdi,1),%xmm1
  35:	c5 fb 10 54 39 08    	vmovsd 0x8(%rcx,%rdi,1),%xmm2
  3b:	c5 f3 5c 0c 3a       	vsubsd (%rdx,%rdi,1),%xmm1,%xmm1
  40:	c5 eb 5c 54 3a 08    	vsubsd 0x8(%rdx,%rdi,1),%xmm2,%xmm2
  46:	c5 eb 59 d2          	vmulsd %xmm2,%xmm2,%xmm2
  4a:	c4 e2 f1 b9 d1       	vfmadd231sd %xmm1,%xmm1,%xmm2
  4f:	c5 fb 10 4c 39 10    	vmovsd 0x10(%rcx,%rdi,1),%xmm1
  55:	c5 f3 5c 4c 3a 10    	vsubsd 0x10(%rdx,%rdi,1),%xmm1,%xmm1
  5b:	c4 e2 f1 a9 ca       	vfmadd213sd %xmm2,%xmm1,%xmm1
  60:	c5 fb 5f c9          	vmaxsd %xmm1,%xmm0,%xmm1
  64:	c5 f3 51 c9          	vsqrtsd %xmm1,%xmm1,%xmm1
  68:	c4 a1 73 58 0c c0    	vaddsd (%rax,%r8,8),%xmm1,%xmm1
  6e:	c4 a1 7b 11 0c c6    	vmovsd %xmm1,(%rsi,%r8,8)
  74:	49 ff c0             	inc    %r8
  77:	48 83 c7 18          	add    $0x18,%rdi
  7b:	49 83 f8 05          	cmp    $0x5,%r8
  7f:	75 af                	jne    30 <sqrt_add_fusion+0x30>
  81:	31 c0                	xor    %eax,%eax
  83:	5d                   	pop    %rbp
  84:	c3                   	ret
