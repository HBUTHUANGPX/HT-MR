
/home/ubuntu/HPX_LOCO_2/htmr-oracle/recorded-targets/dump/module_0213.jit_batched.obj-file.broadcast_subtract_fusion_kernel_module.o:     file format elf64-x86-64


Disassembly of section .ltext:

0000000000000000 <broadcast_subtract_fusion>:
   0:	55                   	push   %rbp
   1:	48 89 e5             	mov    %rsp,%rbp
   4:	48 8b 4f 18          	mov    0x18(%rdi),%rcx
   8:	48 8b 11             	mov    (%rcx),%rdx
   b:	48 8b 41 10          	mov    0x10(%rcx),%rax
   f:	48 8b 49 20          	mov    0x20(%rcx),%rcx
  13:	c5 fb 10 02          	vmovsd (%rdx),%xmm0
  17:	c5 fb 10 4a 08       	vmovsd 0x8(%rdx),%xmm1
  1c:	c5 fb 10 52 10       	vmovsd 0x10(%rdx),%xmm2
  21:	ba 10 00 00 00       	mov    $0x10,%edx
  26:	66 2e 0f 1f 84 00 00 	cs nopw 0x0(%rax,%rax,1)
  2d:	00 00 00 
  30:	c5 fb 10 5c 10 f0    	vmovsd -0x10(%rax,%rdx,1),%xmm3
  36:	c5 e3 5c d8          	vsubsd %xmm0,%xmm3,%xmm3
  3a:	c5 fb 10 64 10 f8    	vmovsd -0x8(%rax,%rdx,1),%xmm4
  40:	c5 db 5c e1          	vsubsd %xmm1,%xmm4,%xmm4
  44:	c5 fb 11 5c 11 f0    	vmovsd %xmm3,-0x10(%rcx,%rdx,1)
  4a:	c5 fb 11 64 11 f8    	vmovsd %xmm4,-0x8(%rcx,%rdx,1)
  50:	c5 fb 10 1c 10       	vmovsd (%rax,%rdx,1),%xmm3
  55:	c5 e3 5c da          	vsubsd %xmm2,%xmm3,%xmm3
  59:	c5 fb 11 1c 11       	vmovsd %xmm3,(%rcx,%rdx,1)
  5e:	48 83 c2 18          	add    $0x18,%rdx
  62:	48 81 fa 60 01 00 00 	cmp    $0x160,%rdx
  69:	75 c5                	jne    30 <broadcast_subtract_fusion+0x30>
  6b:	31 c0                	xor    %eax,%eax
  6d:	5d                   	pop    %rbp
  6e:	c3                   	ret
