break *0x7fff9f95cf50
commands
silent
printf "DOT_DEVICE=%p m=%ld n=%ld\n", $rdi, $r8, $r9
if $rdi != 0
printf "DOT_DEVICE_THREADS=%d\n", *(int*)($rdi+8)
end
continue
end
