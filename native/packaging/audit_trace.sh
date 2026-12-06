#!/usr/bin/env bash
# Audit strace -f -qq -s 4096 -e trace=execve,openat logs. No Python.
set -euo pipefail
(( $# > 0 )) || { echo 'Usage: audit_trace.sh TRACE ...' >&2; exit 2; }
perl -MJSON::PP -e '
 my ($execs,$opens,$badexec,$badopen)=(0,0,0,0); my @bad;
 for my $file (@ARGV) {
  open my $fh,"<",$file or die "Cannot read trace $file: $!\n";
  my %pending; my $records=0;
  while (my $line=<$fh>) {
   my $pid="single";
   if ($line =~ s/^\s*(?:\[pid\s+(\d+)\]|(\d+))\s+//) {$pid=defined($1)?$1:$2;}
   if ($line =~ /^(.*)<unfinished \.\.\.>\s*$/) {
    die "Duplicate unfinished syscall\n" if exists $pending{$pid};
    $pending{$pid}=$1; next;
   }
   if ($line =~ /^<\.\.\. \w+ resumed>(.*)/) {
    die "Unmatched resumed syscall\n" unless exists $pending{$pid};
    $line=delete($pending{$pid}).$1;
   }
   die "Unparsed split record\n" if $line =~ /unfinished|resumed>/;
   if ($line =~ /^execve\("([^"]*)"/) {
    ++$records; ++$execs; my $p=$1;
    if ($p =~ m{(?:^|/)python[^/]*$}) {++$badexec; push @bad,"$file: $line";}
   } elsif ($line =~ /^openat\([^,]+, "([^"]*)".*\)\s+=\s+(-?\d+)/) {
    ++$records; my ($p,$fd)=($1,$2);
    if ($fd>=0) {
     ++$opens;
     if ($p =~ m{\.pyc?$|(?:^|/)libpython[^/]*$|site-packages|anaconda|\.venv|/home/ubuntu/HPX_LOCO_2/HT-MR(?:/|$)}) {
      ++$badopen; push @bad,"$file: $line";
     }
    }
   } elsif ($line =~ /^(?:openat|execve)\(/) {die "Unparsed syscall record: $file: $line\n";}
  }
  die "Unfinished syscall records\n" if keys %pending;
  die "Empty/nontrace input: $file\n" unless $records;
 }
 print JSON::PP->new->canonical->pretty->encode({execve=>$execs,successful_openat=>$opens,python_execve=>$badexec,forbidden_successful_openat=>$badopen,violations=>\@bad,pass=>($badexec+$badopen==0 ? JSON::PP::true : JSON::PP::false)});
 exit(($badexec+$badopen)>0 ? 1 : 0);
' "$@"
