#!/usr/bin/perl
# SPDX-License-Identifier: BSD-2-Clause-Patent
# org.unixnu.dijun-esp-bootstrap.pl — Xiaomi 15S Pro (dijun / O2S / XRING O1)
# Automatic ESP staging importer & post-import ESP cleaner for macOS 27.3.
#
# Handles:
#   1. First-boot / WoA-updated fingerprint assets in EFI/UniXNU/Firmware/:
#        - gf_ta.ta                 -> /var/db/jinghu-fp/gf_ta.ta (0600, update if missing/changed)
#        - dijun_reefs_factory.bin  -> /var/db/jinghu-fp/reefs.bin (0600, ONLY if missing — preserves enrolled templates!)
#        - dijun_reefs_force.bin    -> /var/db/jinghu-fp/reefs.bin (0600, explicit overwrite with .prev.bak backup)
#        - gf_model_asp.bin         -> /var/db/jinghu-fp/gf_model_asp.bin (0600)
#        - gf_model_mistouch.bin    -> /var/db/jinghu-fp/gf_model_mistouch.bin (0600)
#   2. First-boot O1 Deployer overlay in EFI/UniXNU/Payloads/:
#        - o1-system-overlay.tar    -> verified clean-OOBE extract (/Applications, /Library, /usr/local/bin)
#        - oobe-seed-manifest.json  -> cleaned up after overlay sync
#   3. Future WoA / Android declarative firmware update manifest:
#        - EFI/UniXNU/Firmware/sync_manifest.json (schema: o1_esp_sync_v1)
#          Allows Windows (WoA) or Android updaters to stage new firmware/TA/calibration files
#          onto ESP and have macOS import + SHA-256 verify + clean up ESP automatically on next boot.
#   4. Post-import ESP cleanup:
#        - Safely deletes imported one-time staging files from 4096B FAT32 ESP (LFN + 8.3 0xE5,
#          FAT1 == FAT2 cluster free, FSInfo invalidate, sync + readback verification).
#        - NEVER touches boot-critical payloads (kernel.macho*, unixnu.toml, root-policies.bin,
#          mali_csffw.bin, WIFI_MT6639_*, BT_RAM_CODE_MT6639_*).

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

my $DRY_RUN = 0;
my $LOG_PATH = '';
while (@ARGV) {
    my $a = shift @ARGV;
    if ($a eq '--dry-run') {
        $DRY_RUN = 1;
    } elsif ($a eq '--log') {
        $LOG_PATH = shift @ARGV // '';
    } else {
        die "Usage: $0 [--dry-run] [--log <path>]\n";
    }
}

my $LOG_FH;
if ($LOG_PATH ne '') {
    open($LOG_FH, '>>:encoding(UTF-8)', $LOG_PATH) or die "Cannot open log $LOG_PATH: $!\n";
}

sub log_msg {
    my ($msg) = @_;
    my $ts = strftime('%Y-%m-%d %H:%M:%S', localtime);
    my $line = "[$ts] [dijun-esp-bootstrap] $msg\n";
    print STDOUT $line;
    if ($LOG_FH) {
        print $LOG_FH $line;
        $LOG_FH->flush();
    }
}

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

my @ALLOWED_SYNC_DEST_PREFIXES = (
    '/var/db/jinghu-fp/',
    '/Library/Firmware/UniXNU/',
    '/Library/Application Support/DijunStatus/',
    '/Library/PrivilegedHelperTools/',
    '/usr/local/bin/',
);

my %PROTECTED_ESP_BASENAMES = map { lc($_) => 1 } (
    'unixnu.toml',
    'kernel.macho',
    'kernel.macho.adt',
    'kernel.macho.gpuaddon',
    'kernel.macho.trustcache',
    'root-policies.bin',
    'scratch-data.img',
    'mali_csffw.bin',
    'wifi_mt6639_patch_mcu_x12_dx3_1_hdr.bin',
    'wifi_ram_code_mt6639_x12_dx3_1.bin',
    'bt_ram_code_mt6639_x12_dx3_1_hdr.bin',
);

my %ALLOWED_RESTART_SERVICES = map { $_ => 1 } (
    'com.apple.biometrickitd',
);

# ========================================================================
# Hardware Identity Lock (dijun / o2s ONLY)
# ========================================================================

sub check_dijun_identity {
    my $io = `/usr/sbin/ioreg -rd1 -c IOPlatformExpertDevice 2>/dev/null` // '';
    return 0 if $io =~ /o80-pad/i;
    return ($io =~ /o2s/i) ? 1 : 0;
}

# ========================================================================
# 4096B FAT32 ESP Engine (read + safe cluster-freeing delete)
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
        die "FATAL: $dev FAT1 != FAT2, refusing to touch ESP!\n";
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
    return () if $start < 2;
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

# Find entry in dir AND record every preceding LFN slot (even across cluster boundaries)
sub fat32_find_in_dir {
    my ($fs, $dir_clus, $target) = @_;
    my @chain = fat32_follow_chain($fs, $dir_clus);
    my $target_lc = lc($target);
    my $lfn = '';
    my @lfn_slots;
    for my $c (@chain) {
        my $sec_off = fat32_clus_off($fs, $c);
        my $buf = fat32_read_at($fs, $sec_off, $fs->{clus_bytes});
        for (my $off = 0; $off < $fs->{clus_bytes}; $off += 32) {
            my $e = substr($buf, $off, 32);
            my $first = ord(substr($e, 0, 1));
            return undef if $first == 0x00;
            if ($first == 0xE5) {
                $lfn = '';
                @lfn_slots = ();
                next;
            }
            my $attr = ord(substr($e, 11, 1));
            if ($attr == 0x0F) {
                $lfn = _lfn_chars($e) . $lfn;
                push @lfn_slots, [ $sec_off, $off ];
                next;
            }
            my $s83  = _decode_83($e);
            my $name = ($lfn ne '') ? $lfn : $s83;
            my @cur_lfn = @lfn_slots;
            $lfn = '';
            @lfn_slots = ();
            next if ($attr & 0x08);
            if (lc($name) eq $target_lc || lc($s83) eq $target_lc) {
                my ($hi, $lo, $size) = unpack('x20 v x4 v V', $e);
                my $st = ($hi << 16) | $lo;
                return {
                    name        => $name,
                    attr        => $attr,
                    dir_sec_off => $sec_off,
                    dir_ent_off => $off,
                    lfn_slots   => \@cur_lfn,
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

sub discover_esp_device {
    for my $n (0 .. 15) {
        my $dev = "/dev/rdisk$n";
        next unless -e $dev;
        my $fs = eval { fat32_open_info($dev, O_RDONLY) };
        next unless $fs;
        my $has_toml = defined fat32_find_path($fs, 'EFI/UniXNU/unixnu.toml');
        my $has_kern = defined fat32_find_path($fs, 'EFI/UniXNU/Payloads/kernel.macho');
        close($fs->{fh});
        return $dev if ($has_toml && $has_kern);
    }
    return undef;
}

# Safe FAT32 file deletion: marks LFN + 8.3 entries 0xE5, frees FAT1+FAT2 chain,
# invalidates FSInfo, syncs, and verifies removal + FAT1==FAT2 + boot files intact.
sub fat32_delete_path {
    my ($dev, $vpath) = @_;
    my $bn = lc(basename($vpath));
    die "REFUSE to delete protected ESP file: $vpath\n" if $PROTECTED_ESP_BASENAMES{$bn};
    die "REFUSE to delete outside EFI/UniXNU/: $vpath\n"
        unless $vpath =~ m{^EFI/UniXNU/(?:Firmware|Payloads)/[^/]+$}i;

    if ($DRY_RUN) {
        log_msg("[DRY-RUN] would delete ESP:$vpath");
        return 1;
    }

    my $fs = fat32_open_info($dev, O_RDWR) or die "Cannot open $dev O_RDWR for delete\n";
    my $ent = fat32_find_path($fs, $vpath);
    unless (defined $ent) {
        close($fs->{fh});
        return 0;
    }
    my @chain = ($ent->{start_clus} >= 2) ? fat32_follow_chain($fs, $ent->{start_clus}) : ();

    # 1. Mark all LFN slots + 8.3 entry with 0xE5 (grouped per directory sector)
    my %by_sec;
    for my $slot (@{$ent->{lfn_slots}}) {
        push @{$by_sec{$slot->[0]}}, $slot->[1];
    }
    push @{$by_sec{$ent->{dir_sec_off}}}, $ent->{dir_ent_off};
    for my $sec_off (sort { $a <=> $b } keys %by_sec) {
        my $sec = fat32_read_at($fs, $sec_off, $fs->{clus_bytes});
        for my $doff (@{$by_sec{$sec_off}}) {
            substr($sec, $doff, 1, chr(0xE5));
        }
        fat32_write_at($fs, $sec_off, $sec);
    }

    # 2. Free cluster chain in FAT1 and FAT2
    if (@chain) {
        my $fat = $fs->{fat};
        for my $c (@chain) {
            $fat->[$c] = ($fat->[$c] & 0xF0000000);
        }
        my $new_fat = pack('V*', @$fat);
        die "Internal FAT size mismatch\n" unless length($new_fat) == $fs->{fat_bytes};
        fat32_write_at($fs, $fs->{fat1_off}, $new_fat);
        fat32_write_at($fs, $fs->{fat2_off}, $new_fat);
    }

    # 3. Invalidate FSInfo hint
    if ($fs->{fsinfo_sec} > 0 && $fs->{fsinfo_sec} < $fs->{rsvd}) {
        my $fsi = fat32_read_at($fs, $fs->{fsinfo_sec} * $fs->{bps}, $fs->{bps});
        if (substr($fsi, 0, 4) eq 'RRaA' && substr($fsi, 484, 4) eq 'rrAa') {
            substr($fsi, 488, 8, pack('VV', 0xFFFFFFFF, 0xFFFFFFFF));
            fat32_write_at($fs, $fs->{fsinfo_sec} * $fs->{bps}, $fsi);
        }
    }
    close($fs->{fh});
    system('/bin/sync');

    # 4. Fresh read-only verify: deleted + FAT1==FAT2 + boot files intact
    my $vfs = fat32_open_info($dev, O_RDONLY) or die "Post-delete verify open failed\n";
    my $still = fat32_find_path($vfs, $vpath);
    my $has_k = defined fat32_find_path($vfs, 'EFI/UniXNU/Payloads/kernel.macho');
    my $has_t = defined fat32_find_path($vfs, 'EFI/UniXNU/unixnu.toml');
    close($vfs->{fh});
    die "Post-delete verify failed on $vpath\n" if defined($still) || !$has_k || !$has_t;
    log_msg(sprintf("cleaned ESP:%s (freed %d clusters / %.2f MiB)",
        $vpath, scalar(@chain), (scalar(@chain) * 4096) / (1024 * 1024)));
    return 1;
}

# ========================================================================
# Helpers: atomic verified file write, OOBE guard, overlay extract
# ========================================================================

sub sha256_bytes {
    my ($raw) = @_;
    my $sha = Digest::SHA->new(256);
    $sha->add($raw);
    return lc($sha->hexdigest);
}

sub sha256_file {
    my ($path) = @_;
    return '' unless -f $path;
    my $sha = Digest::SHA->new(256);
    $sha->addfile($path, 'b');
    return lc($sha->hexdigest);
}

sub atomic_write_verified {
    my ($dest, $raw, $mode) = @_;
    $mode //= 0600;
    my $want_sha = sha256_bytes($raw);
    if ($DRY_RUN) {
        log_msg(sprintf("[DRY-RUN] would write %s (%d B, mode=%04o, sha=%s...)",
            $dest, length($raw), $mode, substr($want_sha, 0, 12)));
        return 1;
    }
    make_path(dirname($dest)) unless -d dirname($dest);
    if (dirname($dest) eq '/var/db/jinghu-fp') {
        chmod 0700, '/var/db/jinghu-fp';
        chown 0, 0, '/var/db/jinghu-fp';
    }
    my $tmp = "$dest.bootstrap.$$";
    open(my $fh, '>:raw', $tmp) or die "Cannot write $tmp: $!\n";
    my $len = length($raw);
    my $off = 0;
    while ($off < $len) {
        my $n = syswrite($fh, $raw, $len - $off, $off);
        die "write($tmp) failed: $!\n" unless defined($n) && $n > 0;
        $off += $n;
    }
    $fh->flush();
    close($fh);
    chown 0, 0, $tmp;
    chmod $mode, $tmp;
    rename($tmp, $dest) or die "rename($tmp -> $dest) failed: $!\n";
    my $got_sha = sha256_file($dest);
    die "SHA-256 readback mismatch on $dest: $got_sha != $want_sha\n" unless $got_sha eq $want_sha;
    return 1;
}

sub check_clean_oobe_tree {
    my ($root) = @_;
    find(sub {
        return unless -f $_;
        my $bn = lc(basename($File::Find::name));
        die "OOBE guard blocked $File::Find::name\n" if $FORBIDDEN_OOBE{$bn};
        if ($bn eq 'com.apple.loginwindow.plist') {
            open(my $fh, '<:raw', $File::Find::name) or return;
            local $/;
            my $raw = <$fh>;
            close($fh);
            die "OOBE guard blocked autoLoginUser in $File::Find::name\n" if $raw =~ /autoLoginUser/;
        }
    }, $root);
}

sub validate_prefix_dest {
    my ($dest, $prefixes) = @_;
    $dest =~ s{/+$}{};
    die "Illegal dest path: $dest\n" unless $dest =~ m{^/};
    die "Illegal path traversal: $dest\n" if $dest =~ m{(?:^|/)\.\.(?:/|$)};
    my $bn = lc(basename($dest));
    die "OOBE guard blocked dest: $dest\n" if $FORBIDDEN_OOBE{$bn};
    for my $p (@$prefixes) {
        return $dest if index($dest, $p) == 0 && length($dest) > length($p);
    }
    die "Dest outside whitelist: $dest\n";
}

sub apply_overlay_tar {
    my ($tar_bytes) = @_;
    my $tmp = tempdir('dijun_ov_XXXXXX', TMPDIR => 1, CLEANUP => 1);
    my $tar_file = "$tmp/overlay.tar";
    my $out_dir  = "$tmp/unpacked";
    make_path($out_dir);
    open(my $fh, '>:raw', $tar_file) or die $!;
    print $fh $tar_bytes;
    close($fh);
    my $rc = system('/usr/bin/tar', '-xf', $tar_file, '-C', $out_dir);
    die "tar extract failed (rc=$rc)\n" if $rc != 0;
    check_clean_oobe_tree($out_dir);

    my @items;
    my $walk;
    $walk = sub {
        my ($cur, $rel_pre) = @_;
        opendir(my $dh, $cur) or die "opendir $cur: $!\n";
        my @ents = sort grep { $_ ne '.' && $_ ne '..' && $_ ne '.DS_Store' } readdir($dh);
        closedir($dh);
        for my $nm (@ents) {
            my $full = "$cur/$nm";
            my $rel  = $rel_pre eq '' ? $nm : "$rel_pre/$nm";
            my $dest = "/$rel";
            if (-d $full) {
                if ($nm =~ /\.(?:app|bundle|framework|kext|plugin|xpc)$/i) {
                    push @items, [ $full, validate_prefix_dest($dest, \@ALLOWED_OVERLAY_PREFIXES) ];
                } else {
                    $walk->($full, $rel);
                }
            } elsif (-f $full) {
                push @items, [ $full, validate_prefix_dest($dest, \@ALLOWED_OVERLAY_PREFIXES) ];
            }
        }
    };
    $walk->($out_dir, '');

    for my $it (@items) {
        my ($src, $dest) = @$it;
        if ($DRY_RUN) {
            log_msg("[DRY-RUN] would install overlay $dest");
            next;
        }
        make_path(dirname($dest)) unless -d dirname($dest);
        if (-d $src) {
            my $tmp_d = "$dest.ov_new.$$";
            my $bak_d = "$dest.ov_old.$$";
            remove_tree($tmp_d) if -e $tmp_d;
            my $drc = system('/usr/bin/ditto', $src, $tmp_d);
            die "ditto $dest failed\n" if $drc != 0;
            if (-e $dest) {
                remove_tree($bak_d) if -e $bak_d;
                rename($dest, $bak_d) or die "backup $dest failed: $!\n";
            }
            if (!rename($tmp_d, $dest)) {
                rename($bak_d, $dest) if -e $bak_d;
                die "replace $dest failed: $!\n";
            }
            remove_tree($bak_d) if -e $bak_d;
            if (-d "$dest/Contents/MacOS") {
                opendir(my $mdh, "$dest/Contents/MacOS");
                chmod 0755, "$dest/Contents/MacOS/$_" for grep { $_ ne '.' && $_ ne '..' } readdir($mdh);
                closedir($mdh);
            }
            if (-d "$dest/Contents/Resources") {
                opendir(my $rdh, "$dest/Contents/Resources");
                chmod 0755, "$dest/Contents/Resources/$_" for grep { /\.(?:pl|sh|py)$/i } readdir($rdh);
                closedir($rdh);
            }
        } else {
            my $tmp_f = "$dest.ov_new.$$";
            copy($src, $tmp_f) or die "copy $dest failed: $!\n";
            my $mode = (stat($src))[2] & 07777;
            if (index($dest, '/usr/local/bin/') == 0 || index($dest, '/Library/PrivilegedHelperTools/') == 0 || $dest =~ /\.(?:pl|sh)$/i) {
                $mode |= 0755;
            }
            chmod $mode, $tmp_f;
            chown 0, 0, $tmp_f;
            rename($tmp_f, $dest) or die "rename $dest failed: $!\n";
            if (index($dest, '/Library/LaunchDaemons/') == 0 || index($dest, '/Library/LaunchAgents/') == 0) {
                chmod 0644, $dest;
            }
        }
        log_msg("installed overlay $dest");
    }
    return scalar(@items);
}

sub ensure_touchid_host_prereqs {
    return if $DRY_RUN;
    if (!-d '/var/db/jinghu-fp') {
        make_path('/var/db/jinghu-fp');
        chown 0, 0, '/var/db/jinghu-fp';
        chmod 0700, '/var/db/jinghu-fp';
    }
    if (!-f '/var/db/jinghu-fp/owner_uid') {
        atomic_write_verified('/var/db/jinghu-fp/owner_uid', "501\n", 0600);
    }
    if (!-f '/etc/pam.d/sudo_local') {
        atomic_write_verified('/etc/pam.d/sudo_local',
            "# sudo_local: Native Touch ID (com.apple.biometrickitd)\nauth       sufficient     pam_tid.so\n",
            0644);
    }
}

# ========================================================================
# Main Sync & Cleanup Pipeline
# ========================================================================

if ($> != 0 && !$DRY_RUN) {
    die "Must run as root (or pass --dry-run).\n";
}
if (!check_dijun_identity()) {
    log_msg("Non-dijun hardware detected; exiting cleanly.");
    exit 0;
}

my $esp_dev = discover_esp_device();
if (!$esp_dev) {
    log_msg("No 4096B FAT32 UniXNU ESP discovered (skipping).");
    exit 0;
}

my $rfs = fat32_open_info($esp_dev, O_RDONLY);
if (!$rfs) {
    log_msg("Failed to open $esp_dev read-only.");
    exit 0;
}

# Collect all candidate staging files present on ESP right now
my %staged;
my @known_paths = (
    'EFI/UniXNU/Payloads/o1-system-overlay.tar',
    'EFI/UniXNU/Payloads/oobe-seed-manifest.json',
    'EFI/UniXNU/Firmware/gf_ta.ta',
    'EFI/UniXNU/Firmware/dijun_reefs_factory.bin',
    'EFI/UniXNU/Firmware/dijun_reefs_force.bin',
    'EFI/UniXNU/Firmware/gf_model_asp.bin',
    'EFI/UniXNU/Firmware/gf_model_mistouch.bin',
    'EFI/UniXNU/Firmware/sync_manifest.json',
);

for my $vp (@known_paths) {
    my $ent = fat32_find_path($rfs, $vp);
    if (defined $ent) {
        $staged{$vp} = fat32_read_file_bytes($rfs, $ent);
    }
}

# If WoA/Android dropped sync_manifest.json, also read every referenced file from ESP before closing RO handle
my $sync_manifest;
if (exists $staged{'EFI/UniXNU/Firmware/sync_manifest.json'}) {
    $sync_manifest = eval { decode_json($staged{'EFI/UniXNU/Firmware/sync_manifest.json'}) };
    if (ref($sync_manifest) eq 'HASH' && ($sync_manifest->{schema} // '') eq 'o1_esp_sync_v1'
        && ref($sync_manifest->{items}) eq 'ARRAY') {
        for my $it (@{$sync_manifest->{items}}) {
            next unless ref($it) eq 'HASH';
            my $ep = $it->{esp_path} // '';
            next unless $ep =~ m{^EFI/UniXNU/Firmware/[^/]+$}i;
            next if exists $staged{$ep};
            my $ent = fat32_find_path($rfs, $ep);
            $staged{$ep} = fat32_read_file_bytes($rfs, $ent) if defined $ent;
        }
    } else {
        log_msg("WARN: invalid EFI/UniXNU/Firmware/sync_manifest.json ignored");
        $sync_manifest = undef;
    }
}
close($rfs->{fh});

if (!keys %staged) {
    log_msg("ESP $esp_dev is already clean (0 staging files to import/clean).");
    exit 0;
}

log_msg(sprintf("ESP %s found %d staging file(s): %s",
    $esp_dev, scalar(keys %staged), join(', ', sort keys %staged)));

my @to_clean;
my %restart_svcs;

# 1. O1 Deployer first-boot system_overlay tar
if (exists $staged{'EFI/UniXNU/Payloads/o1-system-overlay.tar'}) {
    my $ok = eval { apply_overlay_tar($staged{'EFI/UniXNU/Payloads/o1-system-overlay.tar'}); 1 };
    if ($ok) {
        push @to_clean, 'EFI/UniXNU/Payloads/o1-system-overlay.tar';
        push @to_clean, 'EFI/UniXNU/Payloads/oobe-seed-manifest.json'
            if exists $staged{'EFI/UniXNU/Payloads/oobe-seed-manifest.json'};
    } else {
        log_msg("ERROR applying o1-system-overlay.tar: $@");
    }
} elsif (exists $staged{'EFI/UniXNU/Payloads/oobe-seed-manifest.json'}) {
    push @to_clean, 'EFI/UniXNU/Payloads/oobe-seed-manifest.json';
}

# 2. Goodix Ultrasonic TA & optional models (update if missing or changed, then clean ESP)
for my $pair (
    ['EFI/UniXNU/Firmware/gf_ta.ta',               '/var/db/jinghu-fp/gf_ta.ta',               1],
    ['EFI/UniXNU/Firmware/gf_model_asp.bin',       '/var/db/jinghu-fp/gf_model_asp.bin',       0],
    ['EFI/UniXNU/Firmware/gf_model_mistouch.bin',  '/var/db/jinghu-fp/gf_model_mistouch.bin',  0],
) {
    my ($vp, $dest, $kick_bio) = @$pair;
    next unless exists $staged{$vp};
    my $raw = $staged{$vp};
    next unless length($raw) > 0;
    ensure_touchid_host_prereqs();
    my $new_sha = sha256_bytes($raw);
    my $cur_sha = sha256_file($dest);
    if ($cur_sha eq $new_sha) {
        log_msg("$dest already matches ESP:$vp (sha=" . substr($new_sha, 0, 12) . "...)");
        push @to_clean, $vp;
    } else {
        my $ok = eval { atomic_write_verified($dest, $raw, 0600) };
        if ($ok) {
            log_msg(sprintf("imported %s -> %s (%d B)", $vp, $dest, length($raw)));
            $restart_svcs{'com.apple.biometrickitd'} = 1 if $kick_bio;
            push @to_clean, $vp;
        } else {
            log_msg("ERROR importing $vp: $@");
        }
    }
}

# 3. Factory ultrasonic calibration JFFS (NEVER overwrite existing user reefs.bin!)
if (exists $staged{'EFI/UniXNU/Firmware/dijun_reefs_factory.bin'}) {
    my $vp   = 'EFI/UniXNU/Firmware/dijun_reefs_factory.bin';
    my $dest = '/var/db/jinghu-fp/reefs.bin';
    my $raw  = $staged{$vp};
    ensure_touchid_host_prereqs();
    if (-f $dest && -s $dest >= 16) {
        log_msg("preserving existing $dest (user templates intact); scheduling ESP:$vp cleanup");
        push @to_clean, $vp;
    } elsif (length($raw) >= 16 && unpack('V', substr($raw, 0, 4)) == 0x5346464A) {
        my $ok = eval { atomic_write_verified($dest, $raw, 0600) };
        if ($ok) {
            log_msg(sprintf("imported factory calibration %s -> %s (%d B)", $vp, $dest, length($raw)));
            $restart_svcs{'com.apple.biometrickitd'} = 1;
            push @to_clean, $vp;
        } else {
            log_msg("ERROR importing $vp: $@");
        }
    } else {
        log_msg("WARN: $vp failed JFFS magic check; skipping import and cleaning ESP");
        push @to_clean, $vp;
    }
}

# 4. Explicit force-replace calibration JFFS (e.g. from WoA calibration updater)
if (exists $staged{'EFI/UniXNU/Firmware/dijun_reefs_force.bin'}) {
    my $vp   = 'EFI/UniXNU/Firmware/dijun_reefs_force.bin';
    my $dest = '/var/db/jinghu-fp/reefs.bin';
    my $raw  = $staged{$vp};
    ensure_touchid_host_prereqs();
    if (length($raw) >= 16 && unpack('V', substr($raw, 0, 4)) == 0x5346464A) {
        if (-f $dest && !$DRY_RUN) {
            copy($dest, "$dest.prev.bak");
            chmod 0600, "$dest.prev.bak";
        }
        my $ok = eval { atomic_write_verified($dest, $raw, 0600) };
        if ($ok) {
            log_msg(sprintf("force-updated %s -> %s (%d B)", $vp, $dest, length($raw)));
            $restart_svcs{'com.apple.biometrickitd'} = 1;
            push @to_clean, $vp;
        } else {
            log_msg("ERROR force-importing $vp: $@");
        }
    } else {
        log_msg("WARN: $vp failed JFFS magic check; ignoring");
    }
}

# 5. Declarative WoA / Android firmware sync manifest (o1_esp_sync_v1)
if (defined $sync_manifest) {
    my $all_ok = 1;
    for my $it (@{$sync_manifest->{items}}) {
        next unless ref($it) eq 'HASH';
        my $ep   = $it->{esp_path} // '';
        my $dest = $it->{dest}     // '';
        my $ow   = exists($it->{overwrite}) ? ($it->{overwrite} ? 1 : 0) : 1;
        my $cln  = exists($it->{cleanup_esp}) ? ($it->{cleanup_esp} ? 1 : 0) : 1;
        my $mode = oct($it->{mode} // '0600');
        my $svc  = $it->{restart_service} // '';
        if ($ep !~ m{^EFI/UniXNU/Firmware/[^/]+$}i || !exists $staged{$ep}) {
            log_msg("WARN sync_manifest skipping missing/invalid esp_path: $ep");
            next;
        }
        my $safe_dest = eval { validate_prefix_dest($dest, \@ALLOWED_SYNC_DEST_PREFIXES) };
        if ($@ || !$safe_dest) {
            log_msg("WARN sync_manifest blocked dest $dest: $@");
            $all_ok = 0;
            next;
        }
        if (!$ow && -f $safe_dest && -s $safe_dest > 0) {
            log_msg("sync_manifest preserved existing $safe_dest (overwrite=false)");
            push @to_clean, $ep if $cln;
            next;
        }
        my $raw = $staged{$ep};
        my $ok = eval { atomic_write_verified($safe_dest, $raw, $mode) };
        if ($ok) {
            log_msg(sprintf("sync_manifest imported %s -> %s (%d B)", $ep, $safe_dest, length($raw)));
            $restart_svcs{$svc} = 1 if $svc && $ALLOWED_RESTART_SERVICES{$svc};
            push @to_clean, $ep if $cln;
        } else {
            log_msg("ERROR sync_manifest $ep -> $safe_dest: $@");
            $all_ok = 0;
        }
    }
    push @to_clean, 'EFI/UniXNU/Firmware/sync_manifest.json' if $all_ok;
}

# 6. Clean up all imported one-time staging files from ESP (deduplicated)
my %seen_clean;
for my $vp (@to_clean) {
    next if $seen_clean{$vp}++;
    next if $PROTECTED_ESP_BASENAMES{lc(basename($vp))};
    eval { fat32_delete_path($esp_dev, $vp) };
    log_msg("ERROR cleaning ESP:$vp: $@") if $@;
}

# 7. Restart affected services (e.g. biometrickitd) so Touch ID activates immediately on first boot
if (!$DRY_RUN) {
    for my $svc (sort keys %restart_svcs) {
        log_msg("kicking system/$svc to pick up newly imported assets");
        system('/bin/launchctl', 'kickstart', '-k', "system/$svc");
    }
}

log_msg("bootstrap & ESP cleanup complete.");
exit 0;
