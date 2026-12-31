#!/usr/bin/perl
# SPDX-License-Identifier: BSD-2-Clause-Patent
# dijun_ota_updater.pl — Xiaomi 15S Pro (dijun / O2S / XRING O1)
# Safe in-macOS OTA verifier & ESP applier for O1-macOSPack (o1_macospack_v1).
#
# Invariants:
#   1. Hardware identity check: MUST be XiaoMi,Xring_o1-o2s (NEVER jinghu/o80-pad).
#   2. Strict o1_macospack_v1 manifest + full SHA256SUMS.txt completeness check.
#   3. Hard refuse cross-os_build ESP-only updates (guide user to O1 deployer).
#   4. Kernel binary sanity gate (@0x0=0xfeedfacf, @0x8=0xc0000002, @0x8008=0xc0000002).
#   5. Dynamic 4096B FAT32 ESP discovery (FAT1==FAT2 + EFI/UniXNU/unixnu.toml + kernel.macho).
#   6. Surgical unixnu.toml update (preserves [storage] LBA & existing fallback entries, strips data-reset).
#   7. 100% post-write SHA-256 readback verification on every written ESP file.

use strict;
use warnings;
use utf8;
use IO::Handle;
use Fcntl qw(:seek O_RDONLY O_RDWR);
use Digest::SHA;
use File::Temp qw(tempdir);
use File::Find;
use File::Path qw(make_path remove_tree);
use File::Basename qw(dirname basename);
use File::Copy qw(copy);
use JSON::PP qw(decode_json);
use POSIX qw(strftime);

$| = 1;
binmode(STDOUT, ':utf8');
binmode(STDERR, ':utf8');

my $JSON_OUT = JSON::PP->new->utf8(0)->canonical;

my $STATE_DIR  = '/Library/Application Support/DijunStatus';
my $STATE_FILE = "$STATE_DIR/installed_pack.json";

my %FORBIDDEN_OOBE = map { $_ => 1 } (
    '.applesetupdone',
    'com.apple.setupassistant.managed.plist',
    'kcpassword',
    'unixnu.plist',
);

my @ALLOWED_OVERLAY_PREFIXES = (
    '/Applications/',
    '/Library/Application Support/',
    '/Library/LaunchAgents/',
    '/Library/LaunchDaemons/',
    '/Library/PrivilegedHelperTools/',
    '/usr/local/bin/',
);

my $LOG_FH;

sub log_msg {
    my ($msg) = @_;
    my $line = $msg . "\n";
    print STDOUT $line;
    if ($LOG_FH) {
        print $LOG_FH $line;
        $LOG_FH->flush();
    }
}

sub fail_json_or_die {
    my ($as_json, $msg) = @_;
    $msg //= '未知错误';
    $msg =~ s/\s+at\s+\S+\s+line\s+\d+\.?\s*$//s;
    $msg =~ s/\s+$//s;
    if ($as_json) {
        print STDOUT $JSON_OUT->encode({ ok => JSON::PP::false, error => $msg }) . "\n";
        exit 1;
    }
    log_msg("ERROR: $msg");
    exit 1;
}

# ========================================================================
# System & Hardware Probes
# ========================================================================

sub get_running_os {
    my $ver   = `sw_vers -productVersion 2>/dev/null` // '';
    my $build = `sw_vers -buildVersion 2>/dev/null`   // '';
    chomp($ver, $build);
    my $kver  = `sysctl -n kern.version 2>/dev/null`  // '';
    chomp($kver);
    return ($ver, $build, ($ver && $build) ? "${ver}_${build}" : '', $kver);
}

sub check_device_identity {
    my $io = `ioreg -rd1 -c IOPlatformExpertDevice 2>/dev/null` // '';
    if ($io =~ /o80-pad/i) {
        return (0, "检测到非 dijun 设备 (o80-pad / jinghu)，安全红线已拦截！");
    }
    if ($io !~ /o2s/i) {
        return (0, "未检测到 Xiaomi 15S Pro (o2s) 设备标识，拒绝执行更新。");
    }
    return (1, "dijun");
}

sub read_installed_state {
    return undef unless -f $STATE_FILE;
    open(my $fh, '<:raw', $STATE_FILE) or return undef;
    local $/;
    my $raw = <$fh>;
    close($fh);
    my $obj = eval { decode_json($raw) };
    return (ref($obj) eq 'HASH') ? $obj : undef;
}

sub write_installed_state {
    my ($data) = @_;
    make_path($STATE_DIR) unless -d $STATE_DIR;
    my $tmp = "$STATE_FILE.tmp.$$";
    open(my $fh, '>:raw', $tmp) or die "无法写入状态文件 $tmp: $!\n";
    my $json = JSON::PP->new->utf8->pretty->canonical->encode($data);
    print $fh $json;
    close($fh);
    rename($tmp, $STATE_FILE) or die "无法替换状态文件 $STATE_FILE: $!\n";
    chmod 0644, $STATE_FILE;
}

sub sha256_file {
    my ($path) = @_;
    my $sha = Digest::SHA->new(256);
    $sha->addfile($path, 'b');
    return lc($sha->hexdigest);
}

sub read_file_raw {
    my ($path) = @_;
    open(my $fh, '<:raw', $path) or die "无法读取 $path: $!\n";
    local $/;
    my $data = <$fh>;
    close($fh);
    return defined($data) ? $data : '';
}

# ========================================================================
# 4096B FAT32 ESP Engine (read / verify / atomic in-place write + readback)
# ========================================================================

sub fat32_open_info {
    my ($dev, $oflag) = @_;
    sysopen(my $fh, $dev, $oflag) or return undef;

    my $read_at = sub {
        my ($off, $len) = @_;
        sysseek($fh, $off, SEEK_SET) == $off or die "seek($dev, $off) failed: $!\n";
        my $buf = '';
        while (length($buf) < $len) {
            my $n = sysread($fh, my $chunk, $len - length($buf));
            die "read($dev, $off, $len) failed: $!\n" unless defined($n) && $n > 0;
            $buf .= $chunk;
        }
        return $buf;
    };

    my $bpb = eval { $read_at->(0, 4096) };
    if ($@ || !defined($bpb) || length($bpb) != 4096) {
        close($fh);
        return undef;
    }
    my ($bps, $spc, $rsvd, $nfats) = unpack('x11 v C v C', $bpb);
    my ($tot32, $fatsz32, $rootclus, $fsinfo_sec) = unpack('x32 V V x4 V v', $bpb);
    my $fstype = substr($bpb, 82, 8);
    if ($bps != 4096 || $spc != 1 || $nfats != 2 || $fstype ne 'FAT32   ') {
        close($fh);
        return undef;
    }
    my $clus_bytes = $bps * $spc;
    my $fat1_off   = $rsvd * $bps;
    my $fat_bytes  = $fatsz32 * $bps;
    my $fat2_off   = $fat1_off + $fat_bytes;
    my $data_off   = $fat1_off + $nfats * $fat_bytes;
    my $max_clus   = int(($tot32 - $rsvd - $nfats * $fatsz32) / $spc) + 1;

    my $fat1_raw = $read_at->($fat1_off, $fat_bytes);
    my $fat2_raw = $read_at->($fat2_off, $fat_bytes);
    if ($fat1_raw ne $fat2_raw) {
        close($fh);
        die "FATAL: $dev 上 FAT1 != FAT2，拒绝触碰 ESP！\n";
    }
    my @fat = unpack('V*', $fat1_raw);

    return {
        dev        => $dev,
        fh         => $fh,
        bps        => $bps,
        spc        => $spc,
        rsvd       => $rsvd,
        nfats      => $nfats,
        rootclus   => $rootclus,
        fsinfo_sec => $fsinfo_sec,
        clus_bytes => $clus_bytes,
        fat1_off   => $fat1_off,
        fat2_off   => $fat2_off,
        fat_bytes  => $fat_bytes,
        data_off   => $data_off,
        max_clus   => $max_clus,
        fat        => \@fat,
    };
}

sub fat32_read_at {
    my ($fs, $off, $len) = @_;
    my $fh = $fs->{fh};
    sysseek($fh, $off, SEEK_SET) == $off or die "seek($off) failed: $!\n";
    my $buf = '';
    while (length($buf) < $len) {
        my $n = sysread($fh, my $chunk, $len - length($buf));
        die "read($off, $len) failed: $!\n" unless defined($n) && $n > 0;
        $buf .= $chunk;
    }
    return $buf;
}

sub fat32_write_at {
    my ($fs, $off, $data) = @_;
    die "Unaligned write off=$off len=" . length($data) . "\n"
        if ($off % 4096 != 0) || (length($data) % 4096 != 0);
    my $fh = $fs->{fh};
    sysseek($fh, $off, SEEK_SET) == $off or die "seek($off) failed: $!\n";
    my $written = 0;
    my $total = length($data);
    while ($written < $total) {
        my $n = syswrite($fh, $data, $total - $written, $written);
        die "write($off) failed: $!\n" unless defined($n) && $n > 0;
        $written += $n;
    }
}

sub fat32_clus_off {
    my ($fs, $c) = @_;
    die "Invalid cluster $c (max $fs->{max_clus})\n" if $c < 2 || $c > $fs->{max_clus};
    return $fs->{data_off} + ($c - 2) * $fs->{clus_bytes};
}

sub fat32_follow_chain {
    my ($fs, $start) = @_;
    my @chain;
    my %seen;
    my $c = $start;
    my $fat = $fs->{fat};
    while ($c >= 2 && $c <= $fs->{max_clus}) {
        die "FAT loop at cluster $c\n" if $seen{$c}++;
        push @chain, $c;
        my $nxt = $fat->[$c] & 0x0FFFFFFF;
        last if $nxt >= 0x0FFFFFF8;
        die "Bad FAT entry $c -> $nxt\n" if $nxt < 2 || $nxt > $fs->{max_clus};
        $c = $nxt;
    }
    return @chain;
}

sub _decode_83 {
    my ($e) = @_;
    my $n = substr($e, 0, 8); $n =~ s/\s+$//;
    my $x = substr($e, 8, 3); $x =~ s/\s+$//;
    return $x ne '' ? "$n.$x" : $n;
}

sub _lfn_chars {
    my ($e) = @_;
    my $raw = substr($e, 1, 10) . substr($e, 14, 12) . substr($e, 28, 4);
    my $s = '';
    for my $u (unpack('v*', $raw)) {
        last if $u == 0x0000 || $u == 0xFFFF;
        $s .= chr($u & 0xFF);
    }
    return $s;
}

sub fat32_find_in_dir {
    my ($fs, $dir_clus, $target) = @_;
    my @chain = fat32_follow_chain($fs, $dir_clus);
    my $target_lc = lc($target);
    my $lfn = '';
    for my $c (@chain) {
        my $sec_off = fat32_clus_off($fs, $c);
        my $buf = fat32_read_at($fs, $sec_off, $fs->{clus_bytes});
        for (my $off = 0; $off < $fs->{clus_bytes}; $off += 32) {
            my $e = substr($buf, $off, 32);
            my $first = ord(substr($e, 0, 1));
            return undef if $first == 0x00;
            if ($first == 0xE5) { $lfn = ''; next; }
            my $attr = ord(substr($e, 11, 1));
            if ($attr == 0x0F) {
                $lfn = _lfn_chars($e) . $lfn;
                next;
            }
            my $s83  = _decode_83($e);
            my $name = ($lfn ne '') ? $lfn : $s83;
            $lfn = '';
            next if ($attr & 0x08);
            if (lc($name) eq $target_lc || lc($s83) eq $target_lc) {
                my ($hi, $lo, $size) = unpack('x20 v x4 v V', $e);
                my $st = ($hi << 16) | $lo;
                return {
                    name        => $name,
                    attr        => $attr,
                    dir_sec_off => $sec_off,
                    dir_ent_off => $off,
                    start_clus  => $st,
                    size        => $size,
                };
            }
        }
    }
    return undef;
}

sub fat32_find_path {
    my ($fs, $vpath) = @_;
    my @parts = grep { length($_) > 0 } split(m{/}, $vpath);
    my $cur_clus = $fs->{rootclus};
    my $ent;
    for my $i (0 .. $#parts) {
        $ent = fat32_find_in_dir($fs, $cur_clus, $parts[$i]);
        return undef unless defined $ent;
        if ($i < $#parts) {
            return undef unless ($ent->{attr} & 0x10);
            $cur_clus = $ent->{start_clus};
        } else {
            return undef if ($ent->{attr} & 0x10);
        }
    }
    return $ent;
}

sub fat32_read_file_bytes {
    my ($fs, $ent) = @_;
    return '' if $ent->{size} == 0;
    my @chain = fat32_follow_chain($fs, $ent->{start_clus});
    my $out = '';
    my $rem = $ent->{size};
    my $i = 0;
    while ($i < @chain && $rem > 0) {
        my $c0 = $chain[$i];
        my $run = 1;
        while ($i + $run < @chain && $run < 64 && $chain[$i + $run] == $c0 + $run) {
            $run++;
        }
        my $bytes = $run * $fs->{clus_bytes};
        my $buf = fat32_read_at($fs, fat32_clus_off($fs, $c0), $bytes);
        my $take = ($rem < $bytes) ? $rem : $bytes;
        $out .= substr($buf, 0, $take);
        $rem -= $take;
        $i += $run;
    }
    die "Short cluster chain: rem=$rem\n" if $rem != 0;
    return $out;
}

sub fat32_sha256_file {
    my ($fs, $ent) = @_;
    my @chain = fat32_follow_chain($fs, $ent->{start_clus});
    my $sha = Digest::SHA->new(256);
    my $rem = $ent->{size};
    my $i = 0;
    while ($i < @chain && $rem > 0) {
        my $c0 = $chain[$i];
        my $run = 1;
        while ($i + $run < @chain && $run < 64 && $chain[$i + $run] == $c0 + $run) {
            $run++;
        }
        my $bytes = $run * $fs->{clus_bytes};
        my $buf = fat32_read_at($fs, fat32_clus_off($fs, $c0), $bytes);
        my $take = ($rem < $bytes) ? $rem : $bytes;
        $sha->add(substr($buf, 0, $take));
        $rem -= $take;
        $i += $run;
    }
    die "Short cluster chain: rem=$rem\n" if $rem != 0;
    return lc($sha->hexdigest);
}

sub fat32_free_clusters {
    my ($fs) = @_;
    my $fat = $fs->{fat};
    my $free = 0;
    for (my $c = 2; $c <= $fs->{max_clus}; $c++) {
        $free++ if (($fat->[$c] & 0x0FFFFFFF) == 0);
    }
    return $free;
}

sub discover_esp_device {
    for my $n (0 .. 15) {
        my $dev = "/dev/rdisk$n";
        next unless -e $dev;
        my $fs = eval { fat32_open_info($dev, O_RDONLY) };
        next unless $fs;
        my $has_toml = defined fat32_find_path($fs, 'EFI/UniXNU/unixnu.toml');
        my $has_kern = defined fat32_find_path($fs, 'EFI/UniXNU/Payloads/kernel.macho');
        close($fs->{fh});
        if ($has_toml && $has_kern) {
            return $dev;
        }
    }
    return undef;
}

sub fat32_write_and_verify {
    my ($dev, $vpath, $lfile, $local_sha) = @_;
    my $local_size = -s $lfile;
    die "本地文件 $lfile 为空或不存在\n" unless defined($local_size) && $local_size > 0;
    $local_sha //= sha256_file($lfile);

    my $fs = fat32_open_info($dev, O_RDWR)
        or die "无法以读写方式打开 ESP 设备 $dev\n";
    my $ent = fat32_find_path($fs, $vpath);
    unless (defined $ent) {
        close($fs->{fh});
        die "ESP 上不存在目标路径 $vpath\n";
    }

    my @old_chain = ($ent->{start_clus} >= 2) ? fat32_follow_chain($fs, $ent->{start_clus}) : ();
    my $clus_bytes = $fs->{clus_bytes};
    my $need = int(($local_size + $clus_bytes - 1) / $clus_bytes);
    my (@new_chain, @freed);

    if ($need <= @old_chain) {
        @new_chain = @old_chain[0 .. $need - 1];
        @freed     = @old_chain[$need .. $#old_chain] if $need < @old_chain;
    } else {
        @new_chain = @old_chain;
        my $extra = $need - @old_chain;
        my %used = map { $_ => 1 } @old_chain;
        my $fat = $fs->{fat};
        for (my $c = 2; $c <= $fs->{max_clus} && $extra > 0; $c++) {
            if (($fat->[$c] & 0x0FFFFFFF) == 0 && !$used{$c}) {
                push @new_chain, $c;
                $used{$c} = 1;
                $extra--;
            }
        }
        if ($extra > 0) {
            close($fs->{fh});
            die "FATAL: ESP 剩余簇不足（缺少 $extra 簇 = " . ($extra * 4) . " KiB）！\n";
        }
    }

    # Step A: write payload clusters in contiguous runs (up to 64 clusters = 256 KiB)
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
        fat32_write_at($fs, fat32_clus_off($fs, $c0), $buf);
        $ci += $run;
    }
    close($lfh);

    # Step B: update FAT1 and FAT2
    my $fat = $fs->{fat};
    for my $i (0 .. $#new_chain) {
        my $c   = $new_chain[$i];
        my $hi4 = $fat->[$c] & 0xF0000000;
        my $val = ($i < $#new_chain) ? $new_chain[$i + 1] : 0x0FFFFFFF;
        $fat->[$c] = $hi4 | ($val & 0x0FFFFFFF);
    }
    for my $c (@freed) {
        $fat->[$c] = ($fat->[$c] & 0xF0000000);
    }
    my $new_fat_raw = pack('V*', @$fat);
    die "Internal FAT size mismatch\n" unless length($new_fat_raw) == $fs->{fat_bytes};
    fat32_write_at($fs, $fs->{fat1_off}, $new_fat_raw);
    fat32_write_at($fs, $fs->{fat2_off}, $new_fat_raw);

    # Step C: update directory entry
    my $dir_sec = fat32_read_at($fs, $ent->{dir_sec_off}, $clus_bytes);
    my $d_off   = $ent->{dir_ent_off};
    my $new_start = $new_chain[0];
    substr($dir_sec, $d_off + 20, 2, pack('v', ($new_start >> 16) & 0xFFFF));
    substr($dir_sec, $d_off + 26, 2, pack('v', $new_start & 0xFFFF));
    substr($dir_sec, $d_off + 28, 4, pack('V', $local_size));
    fat32_write_at($fs, $ent->{dir_sec_off}, $dir_sec);

    # Step D: invalidate FSInfo free-count hint
    if ($fs->{fsinfo_sec} > 0 && $fs->{fsinfo_sec} < $fs->{rsvd}) {
        my $fsi = fat32_read_at($fs, $fs->{fsinfo_sec} * $fs->{bps}, $fs->{bps});
        if (substr($fsi, 0, 4) eq 'RRaA' && substr($fsi, 484, 4) eq 'rrAa') {
            substr($fsi, 488, 8, pack('VV', 0xFFFFFFFF, 0xFFFFFFFF));
            fat32_write_at($fs, $fs->{fsinfo_sec} * $fs->{bps}, $fsi);
        }
    }
    close($fs->{fh});
    system('sync');

    # Step E: fresh open read-only and verify 100% SHA-256 readback!
    my $vfs = fat32_open_info($dev, O_RDONLY)
        or die "回读复核时无法打开 $dev\n";
    my $vent = fat32_find_path($vfs, $vpath);
    die "回读复核时未找到 $vpath\n" unless defined $vent;
    my $rb_sha = fat32_sha256_file($vfs, $vent);
    my $rb_sz  = $vent->{size};
    close($vfs->{fh});

    die "FATAL READBACK MISMATCH on $vpath: expected=($local_size,$local_sha) got=($rb_sz,$rb_sha)\n"
        unless ($rb_sz == $local_size && $rb_sha eq $local_sha);
    return ($rb_sz, $rb_sha);
}

# ========================================================================
# O1-macOSPack (o1_macospack_v1) Unpack & Strict Verification
# ========================================================================

sub item_matches_dijun {
    my ($item) = @_;
    return 1 unless ref($item) eq 'HASH';
    return 1 unless exists $item->{devices};
    my $devs = $item->{devices};
    return 1 unless ref($devs) eq 'ARRAY' && @$devs > 0;
    for my $d (@$devs) {
        return 1 if lc($d) eq 'dijun' || lc($d) eq 'all' || lc($d) eq 'o1';
    }
    return 0;
}

sub verify_kernel_macho_gate {
    my ($kpath) = @_;
    my $sz = -s $kpath;
    die "kernel.macho 体积异常（$sz B，至少应 >= 50 MiB）"
        unless defined($sz) && $sz >= 50 * 1024 * 1024;
    open(my $fh, '<:raw', $kpath) or die "无法打开 kernel.macho: $!";
    my $hdr = '';
    my $n = read($fh, $hdr, 0x8010);
    close($fh);
    die "kernel.macho 头部读取不足（$n B）" unless defined($n) && $n >= 0x8010;
    my $magic = unpack('V', substr($hdr, 0, 4));
    my $sub0  = unpack('V', substr($hdr, 8, 4));
    my $sub8k = unpack('V', substr($hdr, 0x8008, 4));
    die sprintf("kernel.macho 魔数非法：\@0x0=0x%08x（期望 0xfeedfacf）", $magic)
        unless $magic == 0xfeedfacf;
    die sprintf("kernel.macho arm64e 签名位未封装：\@0x8=0x%08x \@0x8008=0x%08x（均需为 0xc0000002）", $sub0, $sub8k)
        unless ($sub0 == 0xc0000002 && $sub8k == 0xc0000002);
    return ($sz, sprintf("0x%08x", $sub0), sprintf("0x%08x", $sub8k));
}

sub check_clean_oobe_path {
    my ($root, $rel_label) = @_;
    my $check_one = sub {
        my ($fpath, $disp) = @_;
        my $bn = lc(basename($fpath));
        die "纯净 OOBE 安全拦截：禁止文件 $disp" if $FORBIDDEN_OOBE{$bn};
        if ($bn eq 'com.apple.loginwindow.plist') {
            my $raw = read_file_raw($fpath);
            die "纯净 OOBE 安全拦截：$disp 含 autoLoginUser" if $raw =~ /autoLoginUser/;
        }
    };
    if (-f $root) {
        $check_one->($root, $rel_label);
    } elsif (-d $root) {
        find(sub {
            return unless -f $_;
            $check_one->($File::Find::name, $File::Find::name);
        }, $root);
    }
}

sub validate_overlay_dest {
    my ($dest) = @_;
    $dest =~ s{/+$}{};
    die "system_overlay 非法路径：$dest" unless $dest =~ m{^/};
    die "system_overlay 非法路径穿越：$dest" if $dest =~ m{(?:^|/)\.\.(?:/|$)};
    my $allowed = 0;
    for my $pref (@ALLOWED_OVERLAY_PREFIXES) {
        if (index($dest, $pref) == 0 && length($dest) > length($pref)) {
            $allowed = 1;
            last;
        }
    }
    die "system_overlay 目标越出白名单或指向顶层系统目录：$dest" unless $allowed;
    return $dest;
}

sub collect_overlay_dir_items {
    my ($src_dir) = @_;
    my @items;
    my $walk;
    $walk = sub {
        my ($cur_dir, $rel_prefix) = @_;
        opendir(my $dh, $cur_dir) or die "Cannot open $cur_dir: $!";
        my @ents = sort grep { $_ ne '.' && $_ ne '..' && $_ ne '.DS_Store' } readdir($dh);
        closedir($dh);
        for my $name (@ents) {
            my $full = "$cur_dir/$name";
            my $rel  = $rel_prefix eq '' ? $name : "$rel_prefix/$name";
            my $dest = "/$rel";
            if (-d $full) {
                if ($name =~ /\.(?:app|bundle|framework|kext|plugin|xpc)$/i) {
                    push @items, { src => $full, dest => validate_overlay_dest($dest) };
                } else {
                    $walk->($full, $rel);
                }
            } elsif (-f $full) {
                push @items, { src => $full, dest => validate_overlay_dest($dest) };
            }
        }
    };
    $walk->($src_dir, '');
    return @items;
}

sub unpack_and_verify_pack {
    my ($zip_path, $verbose) = @_;
    die "更新包文件不存在：$zip_path" unless -f $zip_path;

    my $tmp = tempdir('dijun_ota_XXXXXX', TMPDIR => 1, CLEANUP => 1);
    my $unpack_dir = "$tmp/pack";
    make_path($unpack_dir);

    log_msg("[1/5] 解压更新包到临时隔离目录…") if $verbose;
    my $rc = system('/usr/bin/unzip', '-q', '-o', $zip_path, '-d', $unpack_dir);
    die "unzip 解压失败（退出码 " . ($rc >> 8) . "）" if $rc != 0;

    # Locate pack root (either root or single top-level directory)
    my $pack_root = $unpack_dir;
    if (!-f "$pack_root/manifest.json") {
        opendir(my $dh, $unpack_dir) or die "无法列举解压目录: $!";
        my @ents = grep { $_ ne '.' && $_ ne '..' && $_ ne '__MACOSX' } readdir($dh);
        closedir($dh);
        if (@ents == 1 && -d "$unpack_dir/$ents[0]" && -f "$unpack_dir/$ents[0]/manifest.json") {
            $pack_root = "$unpack_dir/$ents[0]";
        } else {
            die "更新包根目录（或唯一一级子目录）下未找到 manifest.json";
        }
    }

    # 1. Verify manifest.json
    my $man_raw = read_file_raw("$pack_root/manifest.json");
    my $man = eval { decode_json($man_raw) };
    die "manifest.json JSON 解析失败：$@" unless ref($man) eq 'HASH';
    die "不支持的包 Schema：" . ($man->{schema} // 'none') . "（期望 o1_macospack_v1）"
        unless ($man->{schema} // '') eq 'o1_macospack_v1';

    my $dev_field = lc($man->{device} // '');
    my $dev_ok = ($dev_field eq 'dijun' || $dev_field eq 'all' || $dev_field eq 'o1');
    if ($dev_ok && ref($man->{devices}) eq 'ARRAY' && @{$man->{devices}} > 0) {
        $dev_ok = scalar(grep { lc($_) eq 'dijun' } @{$man->{devices}}) > 0;
    }
    die "机型不匹配：该更新包面向 device=" . ($man->{device} // '?') . "，不支持 dijun (Xiaomi 15S Pro)"
        unless $dev_ok;

    my $pack_ver      = $man->{version}  // '';
    my $pack_os_build = $man->{os_build} // '';
    die "manifest.json 缺少 version 或 os_build 字段" unless $pack_ver && $pack_os_build;

    # 2. Strict SHA256SUMS.txt completeness & integrity check
    log_msg("[2/5] 校验包内 SHA256SUMS.txt 全量完整性…") if $verbose;
    my $sums_file = "$pack_root/SHA256SUMS.txt";
    die "更新包缺少 SHA256SUMS.txt 校验清单" unless -f $sums_file;
    my $sums_raw = read_file_raw($sums_file);
    my %expected_sha;
    for my $line (split(/\r?\n/, $sums_raw)) {
        next if $line =~ /^\s*$/;
        if ($line =~ /^([0-9a-f]{64})  (.+)$/) {
            my ($hex, $rel) = ($1, $2);
            die "SHA256SUMS.txt 含非法路径：$rel"
                if $rel =~ m{^/} || $rel =~ m{(?:^|/)\.\.(?:/|$)} || $rel =~ /\\/;
            die "SHA256SUMS.txt 含重复条目：$rel" if exists $expected_sha{$rel};
            $expected_sha{$rel} = $hex;
        } else {
            die "SHA256SUMS.txt 格式非法：$line";
        }
    }
    die "SHA256SUMS.txt 为空" unless keys %expected_sha;

    my %actual_files;
    find({
        wanted => sub {
            return unless -f $_;
            my $full = $File::Find::name;
            my $rel  = substr($full, length($pack_root) + 1);
            return if $rel eq 'SHA256SUMS.txt';
            return if $rel =~ m{(?:^|/)__MACOSX(?:/|$)};
            $actual_files{$rel} = $full;
        },
        no_chdir => 1,
    }, $pack_root);

    for my $rel (sort keys %expected_sha) {
        die "更新包缺少 SHA256SUMS.txt 登记的文件：$rel" unless exists $actual_files{$rel};
    }
    for my $rel (sort keys %actual_files) {
        die "更新包存在未登记于 SHA256SUMS.txt 的多余文件：$rel" unless exists $expected_sha{$rel};
    }
    for my $rel (sort keys %expected_sha) {
        my $got = sha256_file($actual_files{$rel});
        die "SHA-256 校验失败：$rel（期望 $expected_sha{$rel}，实际 $got）"
            unless $got eq $expected_sha{$rel};
    }

    # 3. Validate ESP payloads + kernel binary gate
    log_msg("[3/5] 校验内核 Mach-O 签名头与全部 ESP 载荷…") if $verbose;
    my $esp_cfg = (ref($man->{esp}) eq 'HASH') ? $man->{esp} : {};
    my $pl_cfg  = (ref($esp_cfg->{payloads}) eq 'HASH') ? $esp_cfg->{payloads} : {};
    my $toml_rel = $esp_cfg->{unixnu_toml} // 'esp/EFI/UniXNU/unixnu.toml';
    my $toml_path = "$pack_root/$toml_rel";
    die "更新包缺少 unixnu.toml：$toml_rel" unless -f $toml_path;

    my @core_names = (
        'kernel.macho',
        'kernel.macho.adt',
        'kernel.macho.gpuaddon',
        'kernel.macho.trustcache',
        'root-policies.bin',
    );
    my %payload_paths;
    my %payload_info;
    for my $nm (@core_names) {
        my $rel = $pl_cfg->{$nm} // "esp/EFI/UniXNU/Payloads/$nm";
        my $p   = "$pack_root/$rel";
        die "更新包缺少必需载荷：$nm ($rel)" unless -f $p && -s $p > 0;
        $payload_paths{$nm} = $p;
        $payload_info{$nm} = {
            rel    => $rel,
            size   => -s $p,
            sha256 => $expected_sha{$rel} // sha256_file($p),
        };
    }
    my ($ksz, $ksub0, $ksub8k) = verify_kernel_macho_gate($payload_paths{'kernel.macho'});

    # 4. Validate optional system_overlay
    my @overlay_items;
    my $ov = $man->{system_overlay};
    if (defined $ov) {
        if (!ref($ov) && length($ov) > 0) {
            my $src_dir = "$pack_root/$ov";
            $src_dir =~ s{/+$}{};
            if (-d $src_dir) {
                check_clean_oobe_path($src_dir, $ov);
                push @overlay_items, collect_overlay_dir_items($src_dir);
            }
        } elsif (ref($ov) eq 'ARRAY') {
            for my $it (@$ov) {
                next unless item_matches_dijun($it);
                my $srel = $it->{src}  // '';
                my $dest = $it->{dest} // '';
                die "system_overlay 条目缺少 src/dest" unless $srel && $dest;
                $dest = validate_overlay_dest($dest);
                my $spath = "$pack_root/$srel";
                die "system_overlay 源文件不存在：$srel" unless -e $spath;
                check_clean_oobe_path($spath, $srel);
                push @overlay_items, { src => $spath, dest => $dest };
            }
        }
    }

    my ($rver, $rbuild, $ros_build, $rkver) = get_running_os();
    my $same_os_build = ($ros_build ne '' && $ros_build eq $pack_os_build) ? 1 : 0;

    return {
        tmp_guard       => $tmp, # keep tempdir alive while returned hash lives
        pack_root       => $pack_root,
        manifest        => $man,
        pack_version    => $pack_ver,
        pack_os_build   => $pack_os_build,
        running_os_build => $ros_build,
        same_os_build   => $same_os_build,
        file_count      => scalar(keys %expected_sha),
        toml_path       => $toml_path,
        payload_paths   => \%payload_paths,
        payload_info    => \%payload_info,
        kernel_gate     => { size => $ksz, at_0x8 => $ksub0, at_0x8008 => $ksub8k },
        overlay_items   => \@overlay_items,
    };
}

# ========================================================================
# Surgical unixnu.toml Updater
# ========================================================================

sub extract_xnu_args_from_toml {
    my ($toml_txt) = @_;
    die "更新包 unixnu.toml 含非法 CRLF 换行" if $toml_txt =~ /\r/;
    my @sections = split(/(?=^\[\[entry\]\])/m, $toml_txt);
    for my $sec (@sections) {
        next unless $sec =~ /^\[\[entry\]\]/;
        if ($sec =~ /^id[ \t]*=[ \t]*"xnu"[ \t]*$/m && $sec =~ /^args[ \t]*=[ \t]*"([^"\n]*)"[ \t]*$/m) {
            my $args = $1;
            die "更新包 unixnu.toml args 含未替换模板占位符" if $args =~ /\{\{[A-Z0-9_]+\}\}/;
            # Safety: strip any data-reset flag on OTA update!
            $args =~ s/(?:^|\s+)data-reset=\d+//g;
            $args =~ s/\s{2,}/ /g;
            $args =~ s/^\s+|\s+$//g;
            return $args;
        }
    }
    die "更新包 unixnu.toml 中未找到 [[entry]] id=\"xnu\" 的 args 配置";
}

sub surgical_update_unixnu_toml {
    my ($cur_toml, $new_template_toml) = @_;
    my $new_args = extract_xnu_args_from_toml($new_template_toml);
    $cur_toml =~ s/\r\n/\n/g;
    # Self-heal if an earlier buggy updater glued `"[[entry]]` onto the args line
    $cur_toml =~ s/"\[\[entry\]\]/"\n[[entry]]/g;
    my @sections = split(/(?=^\[\[entry\]\])/m, $cur_toml);
    my $replaced = 0;
    for my $sec (@sections) {
        if ($sec =~ /^\[\[entry\]\]/ && $sec =~ /^id[ \t]*=[ \t]*"xnu"[ \t]*$/m) {
            # CRITICAL: use [ \t]*$ (horizontal whitespace ONLY), NEVER \s*$ which eats \n and glues [[entry]]!
            if ($sec =~ s/^args[ \t]*=[ \t]*"[^"\n]*"[ \t]*$/args = "$new_args"/m) {
                $replaced = 1;
            }
        }
        $sec .= "\n" if length($sec) > 0 && $sec !~ /\n\z/;
    }
    die "当前 ESP unixnu.toml 中未找到 [[entry]] id=\"xnu\"，拒绝盲写！" unless $replaced;
    my $out = join('', @sections);
    die "合并后 unixnu.toml 含非法占位符" if $out =~ /\{\{[A-Z0-9_]+\}\}/;
    die "合并后 unixnu.toml 含 CRLF" if $out =~ /\r/;
    die "合并后 unixnu.toml 发生 [[entry]] 黏连，已拦截！" if $out =~ /[^\n]\[\[entry\]\]/;
    die "合并后 unixnu.toml 丢失 [storage] LBA 配置，已拦截！"
        unless $out =~ /^first_lba[ \t]*=[ \t]*\d+/m && $out =~ /^last_lba[ \t]*=[ \t]*\d+/m;
    return ($out, $new_args);
}

# ========================================================================
# Commands
# ========================================================================

my $cmd = '';
my $zip_arg = '';
my $log_path = '';
my $dry_run = 0;

while (@ARGV) {
    my $a = shift @ARGV;
    if ($a eq '--status') {
        $cmd = 'status';
    } elsif ($a eq '--verify-pack') {
        $cmd = 'verify-pack';
        $zip_arg = shift @ARGV // '';
    } elsif ($a eq '--apply') {
        $cmd = 'apply';
        $zip_arg = shift @ARGV // '';
    } elsif ($a eq '--log') {
        $log_path = shift @ARGV // '';
    } elsif ($a eq '--dry-run') {
        $dry_run = 1;
    } else {
        die "未知参数：$a\n";
    }
}

if ($log_path ne '') {
    open($LOG_FH, '>:encoding(UTF-8)', $log_path) or die "无法打开日志文件 $log_path: $!\n";
}

if ($cmd eq 'status') {
    my ($dev_ok, $dev_msg) = check_device_identity();
    my ($rver, $rbuild, $ros_build, $rkver) = get_running_os();
    my $inst = read_installed_state();
    my $esp_dev = ($> == 0) ? (discover_esp_device() // '') : '';
    print STDOUT $JSON_OUT->encode({
        ok               => $dev_ok ? JSON::PP::true : JSON::PP::false,
        device           => $dev_ok ? 'dijun' : 'unknown',
        device_note      => $dev_msg,
        os_version       => $rver,
        os_build_short   => $rbuild,
        os_build         => $ros_build,
        kernel_version   => $rkver,
        esp_device       => $esp_dev,
        installed        => $inst,
    }) . "\n";
    exit($dev_ok ? 0 : 1);
}

if ($cmd eq 'verify-pack') {
    my ($dev_ok, $dev_msg) = check_device_identity();
    fail_json_or_die(1, $dev_msg) unless $dev_ok;
    my $res = eval { unpack_and_verify_pack($zip_arg, 0) };
    fail_json_or_die(1, $@) if $@;

    my @ov_dests = map { $_->{dest} } @{$res->{overlay_items}};
    my %pl_summary;
    for my $k (keys %{$res->{payload_info}}) {
        $pl_summary{$k} = {
            size   => $res->{payload_info}{$k}{size},
            sha256 => $res->{payload_info}{$k}{sha256},
        };
    }
    print STDOUT $JSON_OUT->encode({
        ok               => JSON::PP::true,
        device           => 'dijun',
        pack_version     => $res->{pack_version},
        pack_os_build    => $res->{pack_os_build},
        running_os_build => $res->{running_os_build},
        same_os_build    => $res->{same_os_build} ? JSON::PP::true : JSON::PP::false,
        verified_files   => $res->{file_count},
        kernel_gate      => $res->{kernel_gate},
        payloads         => \%pl_summary,
        system_overlay   => \@ov_dests,
    }) . "\n";
    exit 0;
}

if ($cmd eq 'apply') {
    log_msg("==========================================================");
    log_msg("  Xiaomi 15S Pro (dijun) macOS OTA 更新引擎" . ($dry_run ? " [DRY-RUN]" : ""));
    log_msg("==========================================================");

    if (!$dry_run && $> != 0) {
        fail_json_or_die(0, "写入 ESP 需要管理员权限 (root)。");
    }

    my ($dev_ok, $dev_msg) = check_device_identity();
    fail_json_or_die(0, $dev_msg) unless $dev_ok;
    log_msg("✓ 机型校验通过：Xiaomi 15S Pro (o2s / dijun)");

    my $res = eval { unpack_and_verify_pack($zip_arg, 1) };
    fail_json_or_die(0, $@) if $@;

    log_msg(sprintf("✓ 更新包校验通过：v%s | os_build=%s | 共 %d 个文件 SHA-256 100%% 一致",
        $res->{pack_version}, $res->{pack_os_build}, $res->{file_count}));
    log_msg(sprintf("✓ 内核二进制门禁通过：%.2f MiB | \@0x8=%s | \@0x8008=%s",
        $res->{kernel_gate}{size} / (1024 * 1024),
        $res->{kernel_gate}{at_0x8},
        $res->{kernel_gate}{at_0x8008}));

    if (!$res->{same_os_build}) {
        fail_json_or_die(0,
            "跨 macOS 大版本更新拦截：当前系统为 $res->{running_os_build}，更新包面向 $res->{pack_os_build}。\n" .
            "为保护您的 APFS Data 用户数据与系统卷一致性，跨 macOS 大版本升级请使用 Windows/Linux 端「O1 多系统一键部署工具」执行保留数据原地升级（upgrade_macos_preserve_data）。"
        );
    }

    log_msg("[4/5] 探测 4096B FAT32 ESP 分区并校验可用空间…");
    my $esp_dev = discover_esp_device();
    fail_json_or_die(0, "未找到含 EFI/UniXNU/Payloads/kernel.macho 的 4096B FAT32 ESP 分区（需要管理员权限访问 /dev/rdisk*）")
        unless $esp_dev;
    log_msg("✓ 动态发现 ESP 分区：$esp_dev (FAT32 4096B, FAT1==FAT2)");

    my $rfs = fat32_open_info($esp_dev, O_RDONLY)
        or fail_json_or_die(0, "无法只读打开 $esp_dev");

    my $free_clus = fat32_free_clusters($rfs);
    my @write_plan;
    my $net_delta_clus = 0;

    my @payload_order = (
        ['kernel.macho',            1],
        ['kernel.macho.adt',        1],
        ['kernel.macho.gpuaddon',   1],
        ['kernel.macho.trustcache', 1],
        ['root-policies.bin',       0], # optional if not yet created on older dev ESP
    );

    my %final_shas;
    for my $item (@payload_order) {
        my ($nm, $required) = @$item;
        my $vpath = "EFI/UniXNU/Payloads/$nm";
        my $lpath = $res->{payload_paths}{$nm};
        my $lsha  = $res->{payload_info}{$nm}{sha256};
        my $lsz   = $res->{payload_info}{$nm}{size};
        my $ent   = fat32_find_path($rfs, $vpath);
        if (!defined $ent) {
            if ($required) {
                close($rfs->{fh});
                fail_json_or_die(0, "ESP 上缺少必需载荷 $vpath");
            }
            log_msg("  ℹ 跳过可选载荷 $nm（当前 ESP 未创建该文件，不影响启动）");
            next;
        }
        my $cur_sha = fat32_sha256_file($rfs, $ent);
        $final_shas{$nm} = $lsha;
        if ($cur_sha eq $lsha && $ent->{size} == $lsz) {
            log_msg(sprintf("  ✓ [已最新] %-26s %.2f MiB (sha256=%s…)", $nm, $lsz / (1024 * 1024), substr($lsha, 0, 12)));
            next;
        }
        my $old_clus = int(($ent->{size} + 4095) / 4096);
        my $new_clus = int(($lsz + 4095) / 4096);
        $net_delta_clus += ($new_clus - $old_clus);
        push @write_plan, {
            name  => $nm,
            vpath => $vpath,
            lpath => $lpath,
            sha   => $lsha,
            size  => $lsz,
        };
    }

    # Prepare surgical unixnu.toml update
    my $toml_ent = fat32_find_path($rfs, 'EFI/UniXNU/unixnu.toml');
    fail_json_or_die(0, "ESP 上缺少 EFI/UniXNU/unixnu.toml") unless defined $toml_ent;
    my $cur_toml_raw = fat32_read_file_bytes($rfs, $toml_ent);
    my $new_tpl_raw  = read_file_raw($res->{toml_path});
    my ($merged_toml, $merged_args) = eval { surgical_update_unixnu_toml($cur_toml_raw, $new_tpl_raw) };
    if ($@) {
        close($rfs->{fh});
        fail_json_or_die(0, "unixnu.toml 合并失败：$@");
    }
    my $merged_toml_path = "$res->{tmp_guard}/merged_unixnu.toml";
    open(my $tfh, '>:raw', $merged_toml_path) or die $!;
    print $tfh $merged_toml;
    close($tfh);
    my $merged_toml_sha = sha256_file($merged_toml_path);
    my $cur_toml_sha    = fat32_sha256_file($rfs, $toml_ent);
    if ($merged_toml_sha ne $cur_toml_sha) {
        my $old_c = int(($toml_ent->{size} + 4095) / 4096);
        my $new_c = int((length($merged_toml) + 4095) / 4096);
        $net_delta_clus += ($new_c - $old_c);
        push @write_plan, {
            name  => 'unixnu.toml',
            vpath => 'EFI/UniXNU/unixnu.toml',
            lpath => $merged_toml_path,
            sha   => $merged_toml_sha,
            size  => length($merged_toml),
        };
    } else {
        log_msg("  ✓ [已最新] unixnu.toml                boot-args 无需变更");
    }
    close($rfs->{fh});

    # Check free clusters with 2 MiB (512 clusters) safety margin
    my $need_free = ($net_delta_clus > 0 ? $net_delta_clus : 0) + 512;
    log_msg(sprintf("✓ ESP 剩余空间：%.2f MiB（本次净增量 %+.2f MiB）",
        ($free_clus * 4096) / (1024 * 1024),
        ($net_delta_clus * 4096) / (1024 * 1024)));
    if ($free_clus < $need_free) {
        fail_json_or_die(0, sprintf("ESP 剩余空间不足（剩余 %.2f MiB，需预留 %.2f MiB）",
            ($free_clus * 4096) / (1024 * 1024), ($need_free * 4096) / (1024 * 1024)));
    }

    log_msg("[5/5] 写入 ESP 载荷并执行 100% SHA-256 回读核验…");
    if (@write_plan == 0) {
        log_msg("  ℹ 所有 ESP 载荷与 unixnu.toml 已与 v$res->{pack_version} 完全一致，无需覆写闪存。");
    } else {
        my $idx = 0;
        my $tot = scalar(@write_plan);
        for my $w (@write_plan) {
            $idx++;
            log_msg(sprintf("  → [%d/%d] 写入 %-26s (%.2f MiB)…",
                $idx, $tot, $w->{name}, $w->{size} / (1024 * 1024)));
            if ($dry_run) {
                log_msg("    [DRY-RUN] 跳过实际写入 $w->{vpath}");
                next;
            }
            my ($rbsz, $rbsha) = eval { fat32_write_and_verify($esp_dev, $w->{vpath}, $w->{lpath}, $w->{sha}) };
            fail_json_or_die(0, "写入/核验 $w->{vpath} 失败：$@") if $@;
            log_msg(sprintf("  ✓ [%d/%d] %-26s 回读 SHA-256 100%% 一致 (%s…)",
                $idx, $tot, $w->{name}, substr($rbsha, 0, 16)));
        }
    }

    # Optional system_overlay install (e.g. updated DijunStatus.app)
    my @ov_applied;
    for my $ov (@{$res->{overlay_items}}) {
        my ($src, $dest) = ($ov->{src}, $ov->{dest});
        log_msg("  → 应用 system_overlay: $dest");
        if ($dry_run) {
            log_msg("    [DRY-RUN] 跳过实际复制 $dest");
            push @ov_applied, $dest;
            next;
        }
        make_path(dirname($dest)) unless -d dirname($dest);
        if (-d $src) {
            my $tmp_dst = "$dest.ota_new.$$";
            my $bak_dst = "$dest.ota_old.$$";
            remove_tree($tmp_dst) if -e $tmp_dst;
            my $drc = system('/usr/bin/ditto', $src, $tmp_dst);
            fail_json_or_die(0, "ditto 复制 $dest 失败") if $drc != 0;
            if (-e $dest) {
                remove_tree($bak_dst) if -e $bak_dst;
                rename($dest, $bak_dst) or fail_json_or_die(0, "无法备份旧版 $dest: $!");
            }
            if (!rename($tmp_dst, $dest)) {
                rename($bak_dst, $dest) if -e $bak_dst;
                fail_json_or_die(0, "无法替换新版 $dest: $!");
            }
            remove_tree($bak_dst) if -e $bak_dst;
            # Restore executable bits inside .app bundles (in case pack was zipped on Windows)
            if (-d "$dest/Contents/MacOS") {
                opendir(my $mdh, "$dest/Contents/MacOS");
                for my $bin (grep { $_ ne '.' && $_ ne '..' } readdir($mdh)) {
                    chmod 0755, "$dest/Contents/MacOS/$bin";
                }
                closedir($mdh);
            }
            if (-d "$dest/Contents/Resources") {
                opendir(my $rdh, "$dest/Contents/Resources");
                for my $res (grep { /\.(?:pl|sh|py)$/i } readdir($rdh)) {
                    chmod 0755, "$dest/Contents/Resources/$res";
                }
                closedir($rdh);
            }
        } else {
            my $tmp_dst = "$dest.ota_new.$$";
            copy($src, $tmp_dst) or fail_json_or_die(0, "复制 $dest 失败: $!");
            my $mode = (stat($src))[2] & 07777;
            if (index($dest, '/usr/local/bin/') == 0 || index($dest, '/Library/PrivilegedHelperTools/') == 0 || $dest =~ /\.(?:pl|sh)$/i) {
                $mode |= 0755;
            }
            chmod($mode, $tmp_dst);
            rename($tmp_dst, $dest) or fail_json_or_die(0, "原子替换 $dest 失败: $!");
            if (index($dest, '/Library/LaunchDaemons/') == 0 || index($dest, '/Library/LaunchAgents/') == 0) {
                chown 0, 0, $dest;
                chmod 0644, $dest;
            } elsif (index($dest, '/Library/PrivilegedHelperTools/') == 0) {
                chown 0, 0, $dest;
            }
        }
        push @ov_applied, $dest;
        log_msg("  ✓ 已更新 $dest");
    }

    if (!$dry_run) {
        write_installed_state({
            schema          => 'dijun_ota_state_v1',
            device          => 'dijun',
            version         => $res->{pack_version},
            os_build        => $res->{pack_os_build},
            esp_device      => $esp_dev,
            source_zip      => basename($zip_arg),
            updated_at      => strftime('%Y-%m-%dT%H:%M:%S%z', localtime),
            payload_sha256  => \%final_shas,
            overlay_applied => \@ov_applied,
        });
    }

    log_msg("==========================================================");
    log_msg("OTA_APPLY_SUCCESS: v$res->{pack_version} ($res->{pack_os_build}) 已就绪，重启后生效！");
    log_msg("==========================================================");
    exit 0;
}

die "Usage: $0 --status | --verify-pack <pack.zip> | --apply <pack.zip> [--log <path>] [--dry-run]\n";
