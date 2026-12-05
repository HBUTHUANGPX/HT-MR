
/home/ubuntu/HPX_LOCO_2/htmr-oracle/recorded-targets/dump/module_0213.jit_batched.obj-file.bitcast_dynamic-update-slice_fusion.406_kernel_module.o:     file format elf64-x86-64


Disassembly of section .ltext:

0000000000000000 <bitcast_dynamic-update-slice_fusion.406>:
   0:	55                   	push   %rbp
   1:	48 89 e5             	mov    %rsp,%rbp
   4:	53                   	push   %rbx
   5:	4c 8b 47 18          	mov    0x18(%rdi),%r8
   9:	49 8b 00             	mov    (%r8),%rax
   c:	49 8b 48 10          	mov    0x10(%r8),%rcx
  10:	49 8b 50 20          	mov    0x20(%r8),%rdx
  14:	49 8b 70 30          	mov    0x30(%r8),%rsi
  18:	49 8b 78 40          	mov    0x40(%r8),%rdi
  1c:	4d 8b 40 50          	mov    0x50(%r8),%r8
  20:	48 83 c7 10          	add    $0x10,%rdi
  24:	45 31 c9             	xor    %r9d,%r9d
  27:	41 ba 7e 0f 00 00    	mov    $0xf7e,%r10d
  2d:	49 bb 00 00 00 00 00 	movabs $0x0,%r11
  34:	00 00 00 
  37:	c4 c1 7b 10 03       	vmovsd (%r11),%xmm0
  3c:	e9 b3 00 00 00       	jmp    f4 <bitcast_dynamic-update-slice_fusion.406+0xf4>
  41:	66 66 66 66 66 66 2e 	data16 data16 data16 data16 data16 cs nopw 0x0(%rax,%rax,1)
  48:	0f 1f 84 00 00 00 00 
  4f:	00 
  50:	4c 8b 1e             	mov    (%rsi),%r11
  53:	4c 89 db             	mov    %r11,%rbx
  56:	48 c1 fb 3f          	sar    $0x3f,%rbx
  5a:	c4 42 e0 f2 db       	andn   %r11,%rbx,%r11
  5f:	49 81 fb 7e 0f 00 00 	cmp    $0xf7e,%r11
  66:	4d 0f 4d da          	cmovge %r10,%r11
  6a:	49 69 db 10 03 00 00 	imul   $0x310,%r11,%rbx
  71:	4f 8d 1c 5b          	lea    (%r11,%r11,2),%r11
  75:	c4 a1 7b 10 54 da 08 	vmovsd 0x8(%rdx,%r11,8),%xmm2
  7c:	c4 a1 7b 59 0c da    	vmulsd (%rdx,%r11,8),%xmm0,%xmm1
  82:	c5 fb 10 19          	vmovsd (%rcx),%xmm3
  86:	c5 fb 10 61 08       	vmovsd 0x8(%rcx),%xmm4
  8b:	c5 fb 10 6c 1f f0    	vmovsd -0x10(%rdi,%rbx,1),%xmm5
  91:	c4 e2 e1 bd e8       	vfnmadd231sd %xmm0,%xmm3,%xmm5
  96:	c5 e3 59 d9          	vmulsd %xmm1,%xmm3,%xmm3
  9a:	c4 e2 e9 b9 dd       	vfmadd231sd %xmm5,%xmm2,%xmm3
  9f:	c4 81 7b 11 1c 08    	vmovsd %xmm3,(%r8,%r9,1)
  a5:	c5 fb 10 5c 1f f8    	vmovsd -0x8(%rdi,%rbx,1),%xmm3
  ab:	c4 e2 d9 bd d8       	vfnmadd231sd %xmm0,%xmm4,%xmm3
  b0:	c5 db 59 e1          	vmulsd %xmm1,%xmm4,%xmm4
  b4:	c4 e2 e9 b9 e3       	vfmadd231sd %xmm3,%xmm2,%xmm4
  b9:	c4 81 7b 11 64 08 08 	vmovsd %xmm4,0x8(%r8,%r9,1)
  c0:	c5 fb 10 59 10       	vmovsd 0x10(%rcx),%xmm3
  c5:	c5 fb 10 24 1f       	vmovsd (%rdi,%rbx,1),%xmm4
  ca:	c4 e2 e1 bd e0       	vfnmadd231sd %xmm0,%xmm3,%xmm4
  cf:	c5 e3 59 c9          	vmulsd %xmm1,%xmm3,%xmm1
  d3:	c4 e2 e9 b9 cc       	vfmadd231sd %xmm4,%xmm2,%xmm1
  d8:	c4 81 7b 11 4c 08 10 	vmovsd %xmm1,0x10(%r8,%r9,1)
  df:	49 83 c1 18          	add    $0x18,%r9
  e3:	48 83 c7 38          	add    $0x38,%rdi
  e7:	49 81 f9 50 01 00 00 	cmp    $0x150,%r9
  ee:	0f 84 a6 00 00 00    	je     19a <bitcast_dynamic-update-slice_fusion.406+0x19a>
  f4:	4d 85 c9             	test   %r9,%r9
  f7:	0f 85 53 ff ff ff    	jne    50 <bitcast_dynamic-update-slice_fusion.406+0x50>
  fd:	4c 8b 1e             	mov    (%rsi),%r11
 100:	4c 89 db             	mov    %r11,%rbx
 103:	48 c1 fb 3f          	sar    $0x3f,%rbx
 107:	c4 42 e0 f2 db       	andn   %r11,%rbx,%r11
 10c:	49 81 fb 7e 0f 00 00 	cmp    $0xf7e,%r11
 113:	4d 0f 4d da          	cmovge %r10,%r11
 117:	4f 8d 1c 5b          	lea    (%r11,%r11,2),%r11
 11b:	c4 a1 7b 59 0c da    	vmulsd (%rdx,%r11,8),%xmm0,%xmm1
 121:	c5 fb 10 11          	vmovsd (%rcx),%xmm2
 125:	c5 fb 10 59 08       	vmovsd 0x8(%rcx),%xmm3
 12a:	c4 e2 f1 a9 10       	vfmadd213sd (%rax),%xmm1,%xmm2
 12f:	c4 81 7b 11 14 08    	vmovsd %xmm2,(%r8,%r9,1)
 135:	4c 8b 1e             	mov    (%rsi),%r11
 138:	4c 89 db             	mov    %r11,%rbx
 13b:	48 c1 fb 3f          	sar    $0x3f,%rbx
 13f:	c4 42 e0 f2 db       	andn   %r11,%rbx,%r11
 144:	49 81 fb 7e 0f 00 00 	cmp    $0xf7e,%r11
 14b:	4d 0f 4d da          	cmovge %r10,%r11
 14f:	4f 8d 1c 5b          	lea    (%r11,%r11,2),%r11
 153:	c4 a1 7b 59 0c da    	vmulsd (%rdx,%r11,8),%xmm0,%xmm1
 159:	c4 e2 e1 a9 48 08    	vfmadd213sd 0x8(%rax),%xmm3,%xmm1
 15f:	c4 81 7b 11 4c 08 08 	vmovsd %xmm1,0x8(%r8,%r9,1)
 166:	4c 8b 1e             	mov    (%rsi),%r11
 169:	4c 89 db             	mov    %r11,%rbx
 16c:	48 c1 fb 3f          	sar    $0x3f,%rbx
 170:	c4 42 e0 f2 db       	andn   %r11,%rbx,%r11
 175:	49 81 fb 7e 0f 00 00 	cmp    $0xf7e,%r11
 17c:	4d 0f 4d da          	cmovge %r10,%r11
 180:	4f 8d 1c 5b          	lea    (%r11,%r11,2),%r11
 184:	c4 a1 7b 59 14 da    	vmulsd (%rdx,%r11,8),%xmm0,%xmm2
 18a:	c5 fb 10 49 10       	vmovsd 0x10(%rcx),%xmm1
 18f:	c4 e2 e9 a9 48 10    	vfmadd213sd 0x10(%rax),%xmm2,%xmm1
 195:	e9 3e ff ff ff       	jmp    d8 <bitcast_dynamic-update-slice_fusion.406+0xd8>
 19a:	31 c0                	xor    %eax,%eax
 19c:	5b                   	pop    %rbx
 19d:	5d                   	pop    %rbp
 19e:	c3                   	ret
