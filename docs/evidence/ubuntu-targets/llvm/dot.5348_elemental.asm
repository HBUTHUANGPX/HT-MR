
/home/ubuntu/HPX_LOCO_2/htmr-oracle/recorded-targets/dump/module_0213.jit_batched.obj-file.dot.5348_elemental_kernel_module.o:     file format elf64-x86-64


Disassembly of section .ltext:

0000000000000000 <dot.5348_kernel>:
   0:	55                   	push   %rbp
   1:	48 89 e5             	mov    %rsp,%rbp
   4:	48 8b 57 18          	mov    0x18(%rdi),%rdx
   8:	48 8b 02             	mov    (%rdx),%rax
   b:	48 8b 4a 10          	mov    0x10(%rdx),%rcx
   f:	48 8b 52 20          	mov    0x20(%rdx),%rdx
  13:	31 f6                	xor    %esi,%esi
  15:	c5 f9 57 c0          	vxorpd %xmm0,%xmm0,%xmm0
  19:	0f 1f 80 00 00 00 00 	nopl   0x0(%rax)
  20:	c5 fb 10 0c 30       	vmovsd (%rax,%rsi,1),%xmm1
  25:	c5 fb 10 54 30 08    	vmovsd 0x8(%rax,%rsi,1),%xmm2
  2b:	c4 e2 f9 99 0c 31    	vfmadd132sd (%rcx,%rsi,1),%xmm0,%xmm1
  31:	c4 e2 e9 b9 4c 31 18 	vfmadd231sd 0x18(%rcx,%rsi,1),%xmm2,%xmm1
  38:	c5 fb 10 54 30 10    	vmovsd 0x10(%rax,%rsi,1),%xmm2
  3e:	c4 e2 f1 99 54 31 30 	vfmadd132sd 0x30(%rcx,%rsi,1),%xmm1,%xmm2
  45:	c5 fb 11 14 32       	vmovsd %xmm2,(%rdx,%rsi,1)
  4a:	c5 fb 10 0c 30       	vmovsd (%rax,%rsi,1),%xmm1
  4f:	c5 fb 10 54 30 08    	vmovsd 0x8(%rax,%rsi,1),%xmm2
  55:	c4 e2 f9 99 4c 31 08 	vfmadd132sd 0x8(%rcx,%rsi,1),%xmm0,%xmm1
  5c:	c4 e2 e9 b9 4c 31 20 	vfmadd231sd 0x20(%rcx,%rsi,1),%xmm2,%xmm1
  63:	c5 fb 10 54 30 10    	vmovsd 0x10(%rax,%rsi,1),%xmm2
  69:	c4 e2 f1 99 54 31 38 	vfmadd132sd 0x38(%rcx,%rsi,1),%xmm1,%xmm2
  70:	c5 fb 11 54 32 08    	vmovsd %xmm2,0x8(%rdx,%rsi,1)
  76:	c5 fb 10 0c 30       	vmovsd (%rax,%rsi,1),%xmm1
  7b:	c5 fb 10 54 30 08    	vmovsd 0x8(%rax,%rsi,1),%xmm2
  81:	c4 e2 f9 99 4c 31 10 	vfmadd132sd 0x10(%rcx,%rsi,1),%xmm0,%xmm1
  88:	c4 e2 e9 b9 4c 31 28 	vfmadd231sd 0x28(%rcx,%rsi,1),%xmm2,%xmm1
  8f:	c5 fb 10 54 30 10    	vmovsd 0x10(%rax,%rsi,1),%xmm2
  95:	c4 e2 f1 99 54 31 40 	vfmadd132sd 0x40(%rcx,%rsi,1),%xmm1,%xmm2
  9c:	c5 fb 11 54 32 10    	vmovsd %xmm2,0x10(%rdx,%rsi,1)
  a2:	c5 fb 10 4c 30 18    	vmovsd 0x18(%rax,%rsi,1),%xmm1
  a8:	c5 fb 10 54 30 20    	vmovsd 0x20(%rax,%rsi,1),%xmm2
  ae:	c4 e2 f9 99 0c 31    	vfmadd132sd (%rcx,%rsi,1),%xmm0,%xmm1
  b4:	c4 e2 e9 b9 4c 31 18 	vfmadd231sd 0x18(%rcx,%rsi,1),%xmm2,%xmm1
  bb:	c5 fb 10 54 30 28    	vmovsd 0x28(%rax,%rsi,1),%xmm2
  c1:	c4 e2 f1 99 54 31 30 	vfmadd132sd 0x30(%rcx,%rsi,1),%xmm1,%xmm2
  c8:	c5 fb 11 54 32 18    	vmovsd %xmm2,0x18(%rdx,%rsi,1)
  ce:	c5 fb 10 4c 30 18    	vmovsd 0x18(%rax,%rsi,1),%xmm1
  d4:	c5 fb 10 54 30 20    	vmovsd 0x20(%rax,%rsi,1),%xmm2
  da:	c4 e2 f9 99 4c 31 08 	vfmadd132sd 0x8(%rcx,%rsi,1),%xmm0,%xmm1
  e1:	c4 e2 e9 b9 4c 31 20 	vfmadd231sd 0x20(%rcx,%rsi,1),%xmm2,%xmm1
  e8:	c5 fb 10 54 30 28    	vmovsd 0x28(%rax,%rsi,1),%xmm2
  ee:	c4 e2 f1 99 54 31 38 	vfmadd132sd 0x38(%rcx,%rsi,1),%xmm1,%xmm2
  f5:	c5 fb 11 54 32 20    	vmovsd %xmm2,0x20(%rdx,%rsi,1)
  fb:	c5 fb 10 4c 30 18    	vmovsd 0x18(%rax,%rsi,1),%xmm1
 101:	c5 fb 10 54 30 20    	vmovsd 0x20(%rax,%rsi,1),%xmm2
 107:	c4 e2 f9 99 4c 31 10 	vfmadd132sd 0x10(%rcx,%rsi,1),%xmm0,%xmm1
 10e:	c4 e2 e9 b9 4c 31 28 	vfmadd231sd 0x28(%rcx,%rsi,1),%xmm2,%xmm1
 115:	c5 fb 10 54 30 28    	vmovsd 0x28(%rax,%rsi,1),%xmm2
 11b:	c4 e2 f1 99 54 31 40 	vfmadd132sd 0x40(%rcx,%rsi,1),%xmm1,%xmm2
 122:	c5 fb 11 54 32 28    	vmovsd %xmm2,0x28(%rdx,%rsi,1)
 128:	c5 fb 10 4c 30 30    	vmovsd 0x30(%rax,%rsi,1),%xmm1
 12e:	c5 fb 10 54 30 38    	vmovsd 0x38(%rax,%rsi,1),%xmm2
 134:	c4 e2 f9 99 0c 31    	vfmadd132sd (%rcx,%rsi,1),%xmm0,%xmm1
 13a:	c4 e2 e9 b9 4c 31 18 	vfmadd231sd 0x18(%rcx,%rsi,1),%xmm2,%xmm1
 141:	c5 fb 10 54 30 40    	vmovsd 0x40(%rax,%rsi,1),%xmm2
 147:	c4 e2 f1 99 54 31 30 	vfmadd132sd 0x30(%rcx,%rsi,1),%xmm1,%xmm2
 14e:	c5 fb 11 54 32 30    	vmovsd %xmm2,0x30(%rdx,%rsi,1)
 154:	c5 fb 10 4c 30 30    	vmovsd 0x30(%rax,%rsi,1),%xmm1
 15a:	c5 fb 10 54 30 38    	vmovsd 0x38(%rax,%rsi,1),%xmm2
 160:	c4 e2 f9 99 4c 31 08 	vfmadd132sd 0x8(%rcx,%rsi,1),%xmm0,%xmm1
 167:	c4 e2 e9 b9 4c 31 20 	vfmadd231sd 0x20(%rcx,%rsi,1),%xmm2,%xmm1
 16e:	c5 fb 10 54 30 40    	vmovsd 0x40(%rax,%rsi,1),%xmm2
 174:	c4 e2 f1 99 54 31 38 	vfmadd132sd 0x38(%rcx,%rsi,1),%xmm1,%xmm2
 17b:	c5 fb 11 54 32 38    	vmovsd %xmm2,0x38(%rdx,%rsi,1)
 181:	c5 fb 10 4c 30 30    	vmovsd 0x30(%rax,%rsi,1),%xmm1
 187:	c5 fb 10 54 30 38    	vmovsd 0x38(%rax,%rsi,1),%xmm2
 18d:	c4 e2 f9 99 4c 31 10 	vfmadd132sd 0x10(%rcx,%rsi,1),%xmm0,%xmm1
 194:	c4 e2 e9 b9 4c 31 28 	vfmadd231sd 0x28(%rcx,%rsi,1),%xmm2,%xmm1
 19b:	c5 fb 10 54 30 40    	vmovsd 0x40(%rax,%rsi,1),%xmm2
 1a1:	c4 e2 f1 99 54 31 40 	vfmadd132sd 0x40(%rcx,%rsi,1),%xmm1,%xmm2
 1a8:	c5 fb 11 54 32 40    	vmovsd %xmm2,0x40(%rdx,%rsi,1)
 1ae:	48 83 c6 48          	add    $0x48,%rsi
 1b2:	48 81 fe f0 03 00 00 	cmp    $0x3f0,%rsi
 1b9:	0f 85 61 fe ff ff    	jne    20 <dot.5348_kernel+0x20>
 1bf:	31 c0                	xor    %eax,%eax
 1c1:	5d                   	pop    %rbp
 1c2:	c3                   	ret
