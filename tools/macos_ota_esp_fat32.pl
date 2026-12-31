#!/usr/bin/perl
use strict;
use warnings;
use Fcntl qw(:seek O_RDONLY O_RDWR);
use Digest::SHA;

my $mode = shift @ARGV // '';
my $dev  = shift @ARGV // '';
my $vpath = shift @ARGV // '';
my $lfile = shift @ARGV // '';

die "Usage: $0 --verify|--write /dev/rdisk4 EFI/UniXNU/Payloads/kernel.macho /tmp/kernel.macho\n"
    unless ($mode eq '--verify' || $mode eq '--write') && $dev && $vpath && $lfile;

my $oflag = ($mode eq '--write') ? O_RDWR : O_RDONLY;
sysopen(my $fh, $dev, $oflag) or die "Cannot open $dev: $!\n";

sub read_at {
    my ($off, $len) = @_;
    sysseek($fh, $off, SEEK_SET) == $off or die "seek($off) failed: $!\n";
    my $buf = '';
    while (length($buf) < $len) {
        my $n = sysread($fh, my $chunk, $len - length($buf));
        die "read($off, $len) failed: $!\n" unless defined($n) && $n > 0;
        $buf .= $chunk;
    }
    return $buf;
}

sub write_at {
    my ($off, $data) = @_;
    die "Unaligned write off=$off len=" . length($data) . "\n"
        if ($off % 4096 != 0) || (length($data) % 4096 != 0);
    sysseek($fh, $off, SEEK_SET) == $off or die "seek($off) failed: $!\n";
    my $written = 0;
    my $total = length($data);
    while ($written < $total) {
        my $n = syswrite($fh, $data, $total - $written, $written);
        die "write($off) failed: $!\n" unless defined($n) && $n > 0;
        $written += $n;
    }
}

# 1. Parse and strictly validate FAT32 BPB
my $bpb = read_at(0, 4096);
my ($bps, $spc, $rsvd, $nfats) = unpack('x11 v C v C', $bpb);
my ($tot32, $fatsz32, $rootclus, $fsinfo_sec) = unpack('x32 V V x4 V v', $bpb);
my $fstype = substr($bpb, 82, 8);
die "Not a 4096B FAT32 ESP: bps=$bps spc=$spc nfats=$nfats fstype='$fstype'\n"
    unless $bps == 4096 && $spc == 1 && $nfats == 2 && $fstype eq 'FAT32   ';

my $clus_bytes = $bps * $spc;
my $fat1_off   = $rsvd * $bps;
my $fat_bytes  = $fatsz32 * $bps;
my $fat2_off   = $fat1_off + $fat_bytes;
my $data_off   = $fat1_off + $nfats * $fat_bytes;
my $max_clus   = int(($tot32 - $rsvd - $nfats * $fatsz32) / $spc) + 1;

my $fat1_raw = read_at($fat1_off, $fat_bytes);
my $fat2_raw = read_at($fat2_off, $fat_bytes);
die "FATAL: FAT1 != FAT2 on $dev, refusing to touch!\n" unless $fat1_raw eq $fat2_raw;
my @fat = unpack('V*', $fat1_raw);

sub clus_off {
    my ($c) = @_;
    die "Invalid cluster $c (max $max_clus)\n" if $c < 2 || $c > $max_clus;
    return $data_off + ($c - 2) * $clus_bytes;
}

sub follow_chain {
    my ($start) = @_;
    my @chain;
    my %seen;
    my $c = $start;
    while ($c >= 2 && $c <= $max_clus) {
        die "FAT loop at cluster $c\n" if $seen{$c}++;
        push @chain, $c;
        my $nxt = $fat[$c] & 0x0FFFFFFF;
        last if $nxt >= 0x0FFFFFF8;
        die "Bad FAT entry $c -> $nxt\n" if $nxt < 2 || $nxt > $max_clus;
        $c = $nxt;
    }
    return @chain;
}

sub decode_83 {
    my ($e) = @_;
    my $n = substr($e, 0, 8); $n =~ s/\s+$//;
    my $x = substr($e, 8, 3); $x =~ s/\s+$//;
    return $x ne '' ? "$n.$x" : $n;
}

sub lfn_chars {
    my ($e) = @_;
    my $raw = substr($e, 1, 10) . substr($e, 14, 12) . substr($e, 28, 4);
    my $s = '';
    for my $u (unpack('v*', $raw)) {
        last if $u == 0x0000 || $u == 0xFFFF;
        $s .= chr($u & 0xFF);
    }
    return $s;
}

sub find_in_dir {
    my ($dir_clus, $target) = @_;
    my @chain = follow_chain($dir_clus);
    my $target_lc = lc($target);
    my $lfn = '';
    for my $c (@chain) {
        my $sec_off = clus_off($c);
        my $buf = read_at($sec_off, $clus_bytes);
        for (my $off = 0; $off < $clus_bytes; $off += 32) {
            my $e = substr($buf, $off, 32);
            my $first = ord(substr($e, 0, 1));
            return undef if $first == 0x00;
            if ($first == 0xE5) { $lfn = ''; next; }
            my $attr = ord(substr($e, 11, 1));
            if ($attr == 0x0F) {
                $lfn = lfn_chars($e) . $lfn;
                next;
            }
            my $s83 = decode_83($e);
            my $name = ($lfn ne '') ? $lfn : $s83;
            $lfn = '';
            next if ($attr & 0x08); # volume label
            if (lc($name) eq $target_lc || lc($s83) eq $target_lc) {
                my ($hi, $lo, $size) = unpack('x20 v x4 v V', $e);
                my $st = ($hi << 16) | $lo;
                return {
                    name => $name,
                    attr => $attr,
                    dir_sec_off => $sec_off,
                    dir_ent_off => $off,
                    start_clus => $st,
                    size => $size,
                };
            }
        }
    }
    return undef;
}

my @parts = grep { length($_) > 0 } split(m{/}, $vpath);
my $cur_clus = $rootclus;
my $ent;
for my $i (0 .. $#parts) {
    $ent = find_in_dir($cur_clus, $parts[$i]);
    die "Path component '$parts[$i]' not found in $vpath\n" unless defined $ent;
    if ($i < $#parts) {
        die "'$parts[$i]' is not a directory\n" unless ($ent->{attr} & 0x10);
        $cur_clus = $ent->{start_clus};
    } else {
        die "'$parts[$i]' is a directory\n" if ($ent->{attr} & 0x10);
    }
}

sub sha256_fat_file {
    my ($start_clus, $size) = @_;
    my @chain = follow_chain($start_clus);
    my $sha = Digest::SHA->new(256);
    my $rem = $size;
    my $i = 0;
    while ($i < @chain && $rem > 0) {
        # Coalesce contiguous clusters up to 64 (256 KiB) for fast read
        my $c0 = $chain[$i];
        my $run = 1;
        while ($i + $run < @chain && $run < 64 && $chain[$i + $run] == $c0 + $run) {
            $run++;
        }
        my $bytes = $run * $clus_bytes;
        my $buf = read_at(clus_off($c0), $bytes);
        my $take = ($rem < $bytes) ? $rem : $bytes;
        $sha->add(substr($buf, 0, $take));
        $rem -= $take;
        $i += $run;
    }
    die "Short cluster chain: rem=$rem\n" if $rem != 0;
    return $sha->hexdigest;
}

sub sha256_local_file {
    my ($path) = @_;
    my $sha = Digest::SHA->new(256);
    $sha->addfile($path, 'b');
    return $sha->hexdigest;
}

my $local_size = -s $lfile;
die "Local file $lfile missing or empty\n" unless defined($local_size) && $local_size > 0;
my $local_sha = sha256_local_file($lfile);

if ($mode eq '--verify') {
    my $fat_sha = sha256_fat_file($ent->{start_clus}, $ent->{size});
    print "VERIFY $vpath: fat_size=$ent->{size} fat_sha=$fat_sha local_size=$local_size local_sha=$local_sha\n";
    die "SHA256 MISMATCH!\n" unless ($ent->{size} == $local_size && $fat_sha eq $local_sha);
    print "VERIFY PASS 100%\n";
    exit 0;
}

# --write mode: update file in place / grow / shrink atomically, then verify SHA-256 readback!
my @old_chain = ($ent->{start_clus} >= 2) ? follow_chain($ent->{start_clus}) : ();
my $need = int(($local_size + $clus_bytes - 1) / $clus_bytes);
my @new_chain;
my @freed;

if ($need <= @old_chain) {
    @new_chain = @old_chain[0 .. $need - 1];
    @freed = @old_chain[$need .. $#old_chain] if $need < @old_chain;
} else {
    @new_chain = @old_chain;
    my $extra = $need - @old_chain;
    my %used = map { $_ => 1 } @old_chain;
    for (my $c = 2; $c <= $max_clus && $extra > 0; $c++) {
        if (($fat[$c] & 0x0FFFFFFF) == 0 && !$used{$c}) {
            push @new_chain, $c;
            $used{$c} = 1;
            $extra--;
        }
    }
    die "FATAL: Not enough free clusters on ESP (short $extra clusters = " . ($extra * 4) . " KiB)!\n"
        if $extra > 0;
}

# Step A: write all payload clusters in contiguous runs (up to 64 clusters = 256 KiB per write)
open(my $lfh, '<:raw', $lfile) or die "Cannot open $lfile: $!\n";
my $ci = 0;
while ($ci < @new_chain) {
    my $c0 = $new_chain[$ci];
    my $run = 1;
    while ($ci + $run < @new_chain && $run < 64 && $new_chain[$ci + $run] == $c0 + $run) {
        $run++;
    }
    my $chunk_bytes = $run * $clus_bytes;
    my $buf = '';
    while (length($buf) < $chunk_bytes) {
        my $n = read($lfh, my $part, $chunk_bytes - length($buf));
        last unless defined($n) && $n > 0;
        $buf .= $part;
    }
    if (length($buf) < $chunk_bytes) {
        $buf .= ("\0" x ($chunk_bytes - length($buf)));
    }
    write_at(clus_off($c0), $buf);
    $ci += $run;
}
close($lfh);

# Step B: update FAT table in memory and write BOTH FAT1 and FAT2
for my $i (0 .. $#new_chain) {
    my $c = $new_chain[$i];
    my $hi4 = $fat[$c] & 0xF0000000;
    my $val = ($i < $#new_chain) ? $new_chain[$i + 1] : 0x0FFFFFFF;
    $fat[$c] = $hi4 | ($val & 0x0FFFFFFF);
}
for my $c (@freed) {
    $fat[$c] = ($fat[$c] & 0xF0000000);
}
my $new_fat_raw = pack('V*', @fat);
die "Internal FAT size mismatch\n" unless length($new_fat_raw) == $fat_bytes;
write_at($fat1_off, $new_fat_raw);
write_at($fat2_off, $new_fat_raw);

# Step C: update directory entry (start_clus + size)
my $dir_sec = read_at($ent->{dir_sec_off}, $clus_bytes);
my $d_off = $ent->{dir_ent_off};
my $new_start = $new_chain[0];
substr($dir_sec, $d_off + 20, 2, pack('v', ($new_start >> 16) & 0xFFFF));
substr($dir_sec, $d_off + 26, 2, pack('v', $new_start & 0xFFFF));
substr($dir_sec, $d_off + 28, 4, pack('V', $local_size));
write_at($ent->{dir_sec_off}, $dir_sec);

# Step D: invalidate FSInfo free-count hint (set 0xFFFFFFFF so OS/UEFI recomputes accurately)
if ($fsinfo_sec > 0 && $fsinfo_sec < $rsvd) {
    my $fsi = read_at($fsinfo_sec * $bps, $bps);
    if (substr($fsi, 0, 4) eq 'RRaA' && substr($fsi, 484, 4) eq 'rrAa') {
        substr($fsi, 488, 8, pack('VV', 0xFFFFFFFF, 0xFFFFFFFF));
        write_at($fsinfo_sec * $bps, $fsi);
    }
}

system('sync');

# Step E: read back and verify 100% SHA-256 match!
my $rb_sha = sha256_fat_file($new_start, $local_size);
print "WROTE $vpath: size=$local_size clusters=$need start=$new_start rb_sha=$rb_sha\n";
die "FATAL READBACK MISMATCH! expected=$local_sha got=$rb_sha\n" unless $rb_sha eq $local_sha;
print "OTA ESP WRITE + READBACK SHA256 VERIFIED 100%!\n";
