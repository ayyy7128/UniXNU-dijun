// SPDX-License-Identifier: BSD-2-Clause-Patent
// DijunStatus.swift — Xiaomi 15S Pro (dijun / O2S / 25042PN24C / XRING O1 / 16 GiB)
// Native macOS 27.3 Hardware Diagnostics, Live Telemetry & Control Center App
// Adapted from JinghuStatus.swift with responsive portrait/landscape layout for 1440x3200 OLED.
import AppKit
import CoreAudio
import CoreGraphics
import CryptoKit
import Darwin
import Foundation
import IOKit
import IOKit.pwr_mgt
import Metal
import QuartzCore
import UniformTypeIdentifiers

// MARK: - Low-Level System / IOKit / Sysctl Readers (Zero sudo required)

private func readSysctlString(_ name: String) -> String? {
    var size: Int = 0
    guard sysctlbyname(name, nil, &size, nil, 0) == 0, size > 0 else { return nil }
    var buf = [CChar](repeating: 0, count: size + 1)
    guard sysctlbyname(name, &buf, &size, nil, 0) == 0 else { return nil }
    return String(cString: buf).trimmingCharacters(in: .whitespacesAndNewlines)
}

private func readSysctlInt32(_ name: String) -> Int32? {
    var val: Int32 = 0
    var size = MemoryLayout<Int32>.size
    guard sysctlbyname(name, &val, &size, nil, 0) == 0 else { return nil }
    return val
}

private func readIORegProperties(className: String) -> [String: Any] {
    guard let match = IOServiceMatching(className) else { return [:] }
    let svc = IOServiceGetMatchingService(kIOMainPortDefault, match)
    guard svc != 0 else { return [:] }
    defer { IOObjectRelease(svc) }
    var props: Unmanaged<CFMutableDictionary>?
    guard IORegistryEntryCreateCFProperties(svc, &props, kCFAllocatorDefault, 0) == KERN_SUCCESS,
          let dict = props?.takeRetainedValue() as? [String: Any] else {
        return [:]
    }
    return dict
}

private func readNetworkBytes() -> (rx: UInt64, tx: UInt64, en0Ip: String?) {
    var ifaddrPtr: UnsafeMutablePointer<ifaddrs>?
    guard getifaddrs(&ifaddrPtr) == 0, let first = ifaddrPtr else { return (0, 0, nil) }
    defer { freeifaddrs(ifaddrPtr) }
    var rx: UInt64 = 0
    var tx: UInt64 = 0
    var ip: String?
    var ptr: UnsafeMutablePointer<ifaddrs>? = first
    while let cur = ptr {
        let name = String(cString: cur.pointee.ifa_name)
        if name.hasPrefix("en") {
            if let sa = cur.pointee.ifa_addr {
                if sa.pointee.sa_family == UInt8(AF_LINK), let data = cur.pointee.ifa_data {
                    let ifd = data.assumingMemoryBound(to: if_data.self).pointee
                    rx &+= UInt64(ifd.ifi_ibytes)
                    tx &+= UInt64(ifd.ifi_obytes)
                } else if sa.pointee.sa_family == UInt8(AF_INET) && ip == nil {
                    var host = [CChar](repeating: 0, count: Int(NI_MAXHOST))
                    if getnameinfo(sa, socklen_t(sa.pointee.sa_len), &host, socklen_t(host.count), nil, 0, NI_NUMERICHOST) == 0 {
                        let s = String(cString: host)
                        if !s.hasPrefix("169.254.") && s != "127.0.0.1" { ip = s }
                    }
                }
            }
        }
        ptr = cur.pointee.ifa_next
    }
    return (rx, tx, ip)
}

private func readMemoryStats() -> (usedGB: Double, totalGB: Double, pct: Double) {
    let total = Double(ProcessInfo.processInfo.physicalMemory)
    var count = mach_msg_type_number_t(MemoryLayout<vm_statistics64_data_t>.stride / MemoryLayout<integer_t>.stride)
    var vmStat = vm_statistics64()
    let kr = withUnsafeMutablePointer(to: &vmStat) {
        $0.withMemoryRebound(to: integer_t.self, capacity: Int(count)) {
            host_statistics64(mach_host_self(), HOST_VM_INFO64, $0, &count)
        }
    }
    guard kr == KERN_SUCCESS else { return (0, total / 1_073_741_824.0, 0) }
    let page = Double(vm_kernel_page_size)
    let used = Double(vmStat.active_count + vmStat.wire_count + vmStat.compressor_page_count) * page
    let usedGB = used / 1_073_741_824.0
    let totalGB = total / 1_073_741_824.0
    return (usedGB, totalGB, min(100.0, max(0.0, (used / total) * 100.0)))
}

private func readCpuLoadAvg() -> (Double, Double, Double) {
    var loads = [Double](repeating: 0, count: 3)
    if getloadavg(&loads, 3) == 3 {
        return (loads[0], loads[1], loads[2])
    }
    return (0, 0, 0)
}

private func readUptimeString() -> String {
    var bt = timeval()
    var sz = MemoryLayout<timeval>.size
    var mib: [Int32] = [CTL_KERN, KERN_BOOTTIME]
    guard sysctl(&mib, 2, &bt, &sz, nil, 0) == 0 else { return "--" }
    let sec = max(0, Int(Date().timeIntervalSince1970) - bt.tv_sec)
    let h = sec / 3600
    let m = (sec % 3600) / 60
    let s = sec % 60
    if h > 0 { return String(format: "%dh %02dm", h, m) }
    return String(format: "%dm %02ds", m, s)
}

private func readAudioDeviceName(selector: AudioObjectPropertySelector) -> String {
    var devId = AudioDeviceID(0)
    var propSize = UInt32(MemoryLayout<AudioDeviceID>.size)
    var addr = AudioObjectPropertyAddress(
        mSelector: selector,
        mScope: kAudioObjectPropertyScopeGlobal,
        mElement: kAudioObjectPropertyElementMain
    )
    guard AudioObjectGetPropertyData(AudioObjectID(kAudioObjectSystemObject), &addr, 0, nil, &propSize, &devId) == noErr,
          devId != 0 else { return "未检测到音频设备" }
    var name: CFString = "" as CFString
    propSize = UInt32(MemoryLayout<CFString>.size)
    var nameAddr = AudioObjectPropertyAddress(
        mSelector: kAudioObjectPropertyName,
        mScope: kAudioObjectPropertyScopeGlobal,
        mElement: kAudioObjectPropertyElementMain
    )
    if AudioObjectGetPropertyData(devId, &nameAddr, 0, nil, &propSize, &name) == noErr {
        return name as String
    }
    return "音频设备已就绪"
}

private func readDisplayInfo() -> (w: Int, h: Int, lw: Int, lh: Int, hz: Double) {
    let did = CGMainDisplayID()
    guard let mode = CGDisplayCopyDisplayMode(did) else { return (1440, 3200, 720, 1600, 120.0) }
    return (mode.pixelWidth, mode.pixelHeight, mode.width, mode.height, mode.refreshRate)
}

// MARK: - Live Telemetry Snapshot Model

private enum CheckLevel {
    case ok, warn, fail
    var color: NSColor {
        switch self {
        case .ok:   return NSColor(red: 0.19, green: 0.82, blue: 0.35, alpha: 1.0)
        case .warn: return NSColor(red: 1.00, green: 0.62, blue: 0.04, alpha: 1.0)
        case .fail: return NSColor(red: 1.00, green: 0.27, blue: 0.23, alpha: 1.0)
        }
    }
    var badge: String {
        switch self {
        case .ok:   return "正常"
        case .warn: return "待机"
        case .fail: return "异常"
        }
    }
}

private struct SubsystemItem {
    let icon: String
    let title: String
    let summary: String
    let detail: String
    let level: CheckLevel
}

private struct TelemetrySnapshot {
    var timestamp = Date()
    // Display
    var dispPxW = 1440
    var dispPxH = 3200
    var dispLogW = 720
    var dispLogH = 1600
    var dispHz = 120.0
    var tbuFlips: UInt64 = 0
    var tbuFaults: Int = 0
    var brightnessPct: Int = 50
    // DVFS & CPU/GPU/DDR
    var dvfsTier: Int = 1
    var cpuMhz: [Int] = [1411, 1536, 2083, 2592]
    var gpuMhz: Int = 806
    var ddrMbps: Int = 6400
    var schedName: String = "edge"
    var perfLevels: Int = 3
    var loadAvg: (Double, Double, Double) = (0, 0, 0)
    var uptimeStr: String = "--"
    // Mali GPU
    var metalName: String = "ARM Immortalis-G925 MC16"
    var maliTpc: Int = 1
    var maliJobIrqs: UInt64 = 0
    var maliStorms: Int = 0
    var maliDirtySync: UInt64 = 0
    var maliSeedSkips: UInt64 = 0
    var maliDrainUs: Int = 400
    var metalMaxWorkingSetMB: Int = 1024
    // VDEC
    var vdecReady = false
    var vdecHwOn = false
    var vdecClkMhz = 0
    var vdecPoffCount = 0
    var vdecOkFrames = 0
    var vdecErrFrames = 0
    var vdecRaw = ""
    // Battery, SC8585 4:1 Fast Charge & NU1652 Wireless
    var battSoc = 0
    var battMv = 0
    var battMa = 0
    var battWatts = 0.0
    var battTempC = 0.0
    var battCharging = false
    var battExtConnected = false
    var battCycles = 0
    var battFullCap = 6100
    var battDesignCap = 6100
    var adapterWatts = 0
    var adapterDesc = ""
    var cpDiag = ""
    var wlsOnline = false
    var wlsChipPresent = false
    var wlsVoutMv = 0
    var wlsIoutMa = 0
    var wlsDiag = ""
    // Memory & Network
    var memUsedGB = 0.0
    var memTotalGB = 11.81
    var memPct = 0.0
    var netRxBytes: UInt64 = 0
    var netTxBytes: UInt64 = 0
    var netRxKBps = 0.0
    var netTxKBps = 0.0
    var wifiIp: String?
    // dijun-specific Peripherals
    var touchClkKhz = 0
    var audioOutDevice = ""
    var audioInDevice = ""
    var dpRaw = ""
    var npuRaw = ""
    var camRaw = ""
    var sensorsRaw = ""
    var fpStatusRaw = ""
    var fpStage = 0
    var fpGfSess = 0
    var fpFsFiles = 0
    var fpFsBytes = 0
    var fpFodMode = 0
    var fpFodDown = false
    var fpFodSeq = 0
    var perfDiagRaw = ""
}

private final class TelemetryCollector {
    private var prevRx: UInt64 = 0
    private var prevTx: UInt64 = 0
    private var prevNetTime: Date?
    private let metalDev: MTLDevice? = MTLCreateSystemDefaultDevice()

    func collect() -> TelemetrySnapshot {
        var s = TelemetrySnapshot()
        s.timestamp = Date()

        let disp = readDisplayInfo()
        s.dispPxW = disp.w; s.dispPxH = disp.h
        s.dispLogW = disp.lw; s.dispLogH = disp.lh
        s.dispHz = disp.hz

        s.schedName = readSysctlString("kern.sched") ?? "edge"
        s.perfLevels = Int(readSysctlInt32("hw.nperflevels") ?? 3)
        s.loadAvg = readCpuLoadAvg()
        s.uptimeStr = readUptimeString()
        s.maliDrainUs = Int(readSysctlInt32("kern.jinghu_mali_drain_us") ?? 400)

        if let dev = metalDev {
            s.metalName = dev.name
            s.metalMaxWorkingSetMB = Int(dev.recommendedMaxWorkingSetSize / (1024 * 1024))
        }

        // Parse jinghu-perf-diag from AppleARMBacklight
        let blProps = readIORegProperties(className: "AppleARMBacklight")
        if let diag = blProps["jinghu-perf-diag"] as? String {
            s.perfDiagRaw = diag
            parsePerfDiag(diag, into: &s)
        }
        if let dispParams = blProps["IODisplayParameters"] as? [String: Any],
           let br = dispParams["brightness"] as? [String: Any],
           let val = br["value"] as? Int, let mx = br["max"] as? Int, mx > 0 {
            s.brightnessPct = Int(round(Double(val) * 100.0 / Double(mx)))
        }

        // Battery, SC8585 4:1 Charge Pump & NU1652 Wireless from IOPMPowerSource
        let batt = readIORegProperties(className: "IOPMPowerSource")
        s.battSoc = batt["CurrentCapacity"] as? Int ?? 0
        s.battMv = batt["Voltage"] as? Int ?? 0
        s.battMa = batt["Amperage"] as? Int ?? 0
        s.battWatts = Double(s.battMv) * Double(s.battMa) / 1_000_000.0
        if let t = batt["Temperature"] as? Int {
            s.battTempC = Double(t) / 100.0
        }
        s.battCharging = (batt["IsCharging"] as? Bool) ?? false
        s.battExtConnected = (batt["ExternalConnected"] as? Bool) ?? false
        s.cpDiag = batt["CpDiag"] as? String ?? ""
        s.battDesignCap = batt["DesignCapacity"] as? Int ?? 6100
        if let bd = batt["BatteryData"] as? [String: Any] {
            s.battCycles = bd["CycleCount"] as? Int ?? 0
            s.battFullCap = bd["FullChargeCapacity"] as? Int ?? 6100
        }
        if let ad = batt["AdapterDetails"] as? [String: Any] {
            s.adapterWatts = ad["Watts"] as? Int ?? 0
            s.adapterDesc = ad["Description"] as? String ?? ""
        }
        s.wlsOnline = (batt["WlsOnline"] as? Int ?? 0) != 0
        s.wlsChipPresent = (batt["WlsChipPresent"] as? Int ?? 0) != 0
        s.wlsVoutMv = batt["WlsVoutMv"] as? Int ?? 0
        s.wlsIoutMa = batt["WlsIoutMa"] as? Int ?? 0
        s.wlsDiag = batt["WlsDiag"] as? String ?? ""

        // VDEC
        if let vdec = readSysctlString("kern.jinghu_vdec_status") {
            s.vdecRaw = vdec
            s.vdecReady = vdec.contains("ready=1")
            s.vdecHwOn = vdec.contains("hw=1")
            s.vdecClkMhz = extractInt(vdec, pattern: #"clk=(\d+)MHz"#) ?? 0
            s.vdecPoffCount = extractInt(vdec, pattern: #"poff=(\d+)"#) ?? 0
            s.vdecOkFrames = extractInt(vdec, pattern: #"dec\(ok=(\d+)"#) ?? 0
            s.vdecErrFrames = extractInt(vdec, pattern: #"err=(\d+)"#) ?? 0
        }

        // DP, NPU, Camera PMIC, SensorHub
        s.dpRaw = readSysctlString("kern.jinghu_dp_status") ?? ""
        s.npuRaw = readSysctlString("kern.jinghu_npu_status") ?? ""
        s.camRaw = readSysctlString("kern.jinghu_cam_status") ?? ""
        s.sensorsRaw = readSysctlString("kern.jinghu_sensors_status") ?? ""

        // Ultrasonic Touch ID & FOD Gate
        if let fp = readSysctlString("kern.jinghu_fp_status") {
            s.fpStatusRaw = fp
            s.fpStage = extractInt(fp, pattern: #"stage=(\d+)"#) ?? 0
            s.fpGfSess = extractInt(fp, pattern: #"gf_sess=(\d+)"#) ?? 0
            s.fpFsFiles = extractInt(fp, pattern: #"files=(\d+)"#) ?? 0
            s.fpFsBytes = extractInt(fp, pattern: #"bytes=(\d+)"#) ?? 0
        }
        if let fod = readSysctlInt32("kern.jinghu_fp_fod") {
            s.fpFodMode = Int(fod & 0xF)
            s.fpFodDown = ((fod >> 4) & 1) != 0
            s.fpFodSeq = Int((fod >> 8) & 0xFFFF)
        }

        // Memory
        let mem = readMemoryStats()
        s.memUsedGB = mem.usedGB; s.memTotalGB = mem.totalGB; s.memPct = mem.pct

        // Network
        let net = readNetworkBytes()
        s.netRxBytes = net.rx; s.netTxBytes = net.tx; s.wifiIp = net.en0Ip
        if let prevT = prevNetTime {
            let dt = max(0.2, s.timestamp.timeIntervalSince(prevT))
            if net.rx >= prevRx { s.netRxKBps = Double(net.rx - prevRx) / 1024.0 / dt }
            if net.tx >= prevTx { s.netTxKBps = Double(net.tx - prevTx) / 1024.0 / dt }
        }
        prevRx = net.rx; prevTx = net.tx; prevNetTime = s.timestamp

        // Audio
        s.audioOutDevice = readAudioDeviceName(selector: kAudioHardwarePropertyDefaultOutputDevice)
        s.audioInDevice = readAudioDeviceName(selector: kAudioHardwarePropertyDefaultInputDevice)

        return s
    }

    private func parsePerfDiag(_ s: String, into snap: inout TelemetrySnapshot) {
        snap.maliJobIrqs = UInt64(extractInt(s, pattern: #"j=(\d+)"#) ?? 0)
        snap.maliStorms = extractInt(s, pattern: #"s=(\d+)"#) ?? 0
        snap.maliTpc = extractInt(s, pattern: #"tpc=(\d+)"#) ?? 1
        snap.maliDirtySync = UInt64(extractInt(s, pattern: #"ms=(\d+)/"#) ?? 0)
        snap.maliSeedSkips = UInt64(extractInt(s, pattern: #"ms=\d+/(\d+)/"#) ?? 0)
        snap.tbuFlips = UInt64(extractInt(s, pattern: #"tbu=(\d+)"#) ?? 0)
        snap.tbuFaults = extractInt(s, pattern: #",e(\d+)/"#) ?? 0
        snap.touchClkKhz = extractInt(s, pattern: #"tch=(\d+)/"#) ?? 0
        let tier = extractInt(s, pattern: #"t=(\d+)"#) ?? 1
        snap.dvfsTier = tier
        switch tier {
        case 0:
            snap.cpuMhz = [1037, 1200, 1344, 1891]
            snap.gpuMhz = 384
            snap.ddrMbps = 3200
        case 2:
            snap.cpuMhz = [1795, 1891, 3043, 3398]
            snap.gpuMhz = 1200
            snap.ddrMbps = 9600
        default:
            snap.cpuMhz = [1411, 1536, 2083, 2592]
            snap.gpuMhz = 806
            snap.ddrMbps = 6400
        }
    }

    private func extractInt(_ text: String, pattern: String) -> Int? {
        guard let re = try? NSRegularExpression(pattern: pattern),
              let m = re.firstMatch(in: text, range: NSRange(text.startIndex..., in: text)),
              m.numberOfRanges >= 2,
              let r = Range(m.range(at: 1), in: text) else { return nil }
        return Int(text[r])
    }

    func buildSubsystemChecks(_ s: TelemetrySnapshot) -> [SubsystemItem] {
        var items: [SubsystemItem] = []

        // 1. Display & Single-DSI0 120Hz OLED
        items.append(SubsystemItem(
            icon: "iphone",
            title: "6.73\" 2K OLED 屏幕与零拷贝显示",
            summary: "\(s.dispPxW)×\(s.dispPxH) @ \(Int(round(s.dispHz)))Hz · 亮度 \(s.brightnessPct)%",
            detail: "单 DSI0 · RCH9 TBU 翻帧 \(s.tbuFlips) 次 · 故障 \(s.tbuFaults)",
            level: (s.dispHz >= 119.0 && s.tbuFaults == 0) ? .ok : .warn
        ))

        // 2. Mali GPU
        items.append(SubsystemItem(
            icon: "cpu.fill",
            title: "Immortalis-G925 MC16 GPU",
            summary: "Metal V2 · \(s.gpuMhz) MHz · TPC=\(s.maliTpc) · 显存 \(s.metalMaxWorkingSetMB)MB",
            detail: "硬件 IRQ \(s.maliJobIrqs) · 风暴 \(s.maliStorms) · 跳过 \(s.maliSeedSkips)",
            level: (s.maliStorms == 0 && s.maliTpc == 1) ? .ok : .warn
        ))

        // 3. VC9000D VDEC
        let vdecState = s.vdecHwOn ? "运行中 (\(s.vdecClkMhz)MHz)" : "空闲自动下电 (0MHz · 休眠\(s.vdecPoffCount)次)"
        items.append(SubsystemItem(
            icon: "film.fill",
            title: "VC9000D 4K 10-bit 视频硬解",
            summary: s.vdecReady ? "VideoToolbox 原生硬解 · \(vdecState)" : "未就绪",
            detail: "累计硬解 \(s.vdecOkFrames) 帧 · 错误 \(s.vdecErrFrames)",
            level: (s.vdecReady && s.vdecErrFrames == 0) ? .ok : (s.vdecReady ? .warn : .fail)
        ))

        // 4. XRING O1 10-Core AMP & LPDDR5T
        let tierName = s.dvfsTier == 0 ? "Tier 0 冷静" : (s.dvfsTier == 2 ? "Tier 2 满血" : "Tier 1 均衡")
        items.append(SubsystemItem(
            icon: "bolt.horizontal.circle.fill",
            title: "玄戒 O1 10核 AMP & LPDDR5T",
            summary: "\(tierName) · X925 \(s.cpuMhz[3])MHz · DDR \(s.ddrMbps) MT/s",
            detail: "调度 \(s.schedName) (\(s.perfLevels)集群) · 负载 \(String(format: "%.2f / %.2f", s.loadAvg.0, s.loadAvg.1))",
            level: s.perfLevels >= 3 ? .ok : .warn
        ))

        // 5. 6100mAh Battery & SC8585 4:1 Fast Charge
        let pwrSign = s.battWatts >= 0 ? "+" : ""
        let chgStr = s.battCharging ? "充电中" : (s.battExtConnected ? "已接电源" : "电池供电")
        let cpShort = s.cpDiag.isEmpty ? "SC8585 待命" : s.cpDiag
        items.append(SubsystemItem(
            icon: s.battCharging ? "battery.100.bolt" : "battery.75",
            title: "6100mAh 硅碳电池 & SC8585 快充",
            summary: "\(s.battSoc)% (\(chgStr)) · \(pwrSign)\(String(format: "%.1fW", s.battWatts)) · \(String(format: "%.1f°C", s.battTempC))",
            detail: String(format: "%.2fV / %+dmA · 循环%d次 · %@ (%dW)", Double(s.battMv)/1000.0, s.battMa, s.battCycles, cpShort, s.adapterWatts),
            level: (s.battTempC < 43.0 && s.battSoc > 0) ? .ok : .warn
        ))

        // 6. NU1652 Wireless Charge Telemetry
        let wlsSum: String
        if s.wlsOnline {
            let wlsW = Double(s.wlsVoutMv) * Double(s.wlsIoutMa) / 1_000_000.0
            wlsSum = String(format: "无线充电中 · %.1fW (%.2fV / %dmA)", wlsW, Double(s.wlsVoutMv)/1000.0, s.wlsIoutMa)
        } else {
            wlsSum = s.wlsChipPresent ? "NU1652 在线待机 (离座 0 功耗)" : "无线充只读遥测待机"
        }
        items.append(SubsystemItem(
            icon: "wave.3.right.circle.fill",
            title: "NU1652 无线充电遥测",
            summary: wlsSum,
            detail: s.wlsDiag.isEmpty ? "I2C4@0x41 严格只读 + GPIO2[15] 门控" : s.wlsDiag,
            level: .ok
        ))

        // 7. Synaptics S3910P Touch + FOD Gate
        let fodModeStr = s.fpFodMode == 1 ? "录入屏蔽中" : (s.fpFodMode == 2 ? "解锁屏蔽中" : "正常触控")
        items.append(SubsystemItem(
            icon: "hand.tap.fill",
            title: "Synaptics S3910P 触控 & FOD 门控",
            summary: s.touchClkKhz > 0 ? "SPI9 \(s.touchClkKhz) kHz · FOD: \(fodModeStr)" : "SPI9 多点触控在线 · FOD: \(fodModeStr)",
            detail: "10 点电容触控 + 屏下指纹区内核防误触拦截 (按压计数 \(s.fpFodSeq))",
            level: .ok
        ))

        // 8. Apple Native Ultrasonic Touch ID
        let caliOk = s.fpFsBytes >= 200_000
        let fpSummary: String
        if s.fpStage >= 6 && s.fpGfSess > 0 {
            fpSummary = caliOk
                ? "Apple 原生 Touch ID 就绪 · 超声波已校准 (\(s.fpFsBytes / 1024) KiB)"
                : "MiTEE 会话在线 · 等待空屏校准 (fs=\(s.fpFsBytes / 1024) KiB)"
        } else {
            fpSummary = "MiTEE FF-A stage=\(s.fpStage) gf_sess=\(s.fpGfSess)"
        }
        items.append(SubsystemItem(
            icon: "touchid",
            title: "屏下超声波指纹 (Goodix Pacific MP)",
            summary: fpSummary,
            detail: "biometrickitd 原生接入 · REE_FS \(s.fpFsFiles) 文件 · FOD 光环在线",
            level: (s.fpStage >= 6 && s.fpGfSess > 0 && caliOk) ? .ok : .warn
        ))

        // 9. Wi-Fi 7 (MT6639)
        items.append(SubsystemItem(
            icon: "wifi",
            title: "Wi-Fi 7 (MT6639 PCIe1)",
            summary: s.wifiIp != nil ? "已连接 · IP \(s.wifiIp!)" : "未连接局域网",
            detail: String(format: "实时 ↓ %.1f KB/s  ↑ %.1f KB/s · BT UART3 4Mbps", s.netRxKBps, s.netTxKBps),
            level: s.wifiIp != nil ? .ok : .warn
        ))

        // 10. Dual-Speaker Audio & CS47L92 Mic
        items.append(SubsystemItem(
            icon: "hifispeaker.2.fill",
            title: "双扬声器 & CS47L92 全双工音频",
            summary: "输出: \(s.audioOutDevice) · 麦: \(s.audioInDevice)",
            detail: "2×CS35L43 (I2C0) + Halo DSP + HiFi5 ADSP + CS47L92 (I2C2)",
            level: s.audioOutDevice.contains("未检测") ? .warn : .ok
        ))

        // 11. 6-Core VIP9000 NanoQI MP6 NPU
        let npuReady = s.npuRaw.contains("stg=3") || s.npuRaw.contains("stg=6")
        let npuPwr = s.npuRaw.contains("pwr=0x7") || s.npuRaw.contains("pwr=0x1")
        items.append(SubsystemItem(
            icon: "brain.head.profile",
            title: "6核 VIP9000 MP6 NPU (44 TOPS)",
            summary: npuPwr ? "NPU 已上电运行 · SMMUv3 校验通过" : (npuReady ? "6核 NPU 全功能就绪 · 低功耗待机 (0 mW)" : "NPU 初始化中"),
            detail: "5档 OPP (355~1200 MHz AICore / 1450 MHz VDSP) · HPC_TA + RPMsg",
            level: npuReady ? .ok : .warn
        ))

        // 12. SensorHub NS-EL1 & Pre-UVLO LowBatGuard
        let shubOk = s.sensorsRaw.contains("ok=1")
        let guardOn = s.sensorsRaw.contains("guard=1")
        items.append(SubsystemItem(
            icon: "gyroscope",
            title: "SensorHub NS-EL1 & Pre-UVLO 保护",
            summary: shubOk ? "PL320 邮箱在线 · Pre-UVLO 欠压保护\(guardOn ? "已开启" : "待机")" : "SensorHub 探测中",
            detail: "NS DDR 0x45000000 零覆写 · MLDO4=1.8V · PRJ-060 安全隔离",
            level: shubOk ? .ok : .warn
        ))

        // 13. USB-C / DisplayPort Alt-Mode
        let dpActive = s.dpRaw.contains("active=1")
        let dpAtt = s.dpRaw.contains("att=1")
        items.append(SubsystemItem(
            icon: "cable.connector",
            title: "USB-C / DisplayPort Alt-Mode",
            summary: dpActive ? "外接显示器已输出" : (dpAtt ? "USB-C 设备/电源已接入" : "端口就绪 (SC6601A + HL5281)"),
            detail: "PTN3222 + HL5281@I2C13 + ComboPHY TCA · OTG 5V/1.2A",
            level: .ok
        ))

        // 14. Camera PMIC Standby & Unified Memory
        let camOk = s.camRaw.contains("id=0x0d")
        items.append(SubsystemItem(
            icon: "memorychip.fill",
            title: "统一内存 (Bank 1) & 相机安全待机",
            summary: String(format: "内存 %.1f / %.1f GB (%.0f%%) · 已运行 %@", s.memUsedGB, s.memTotalGB, s.memPct, s.uptimeStr),
            detail: camOk ? "相机 WL28681C1@0x35 (id=0x0d) 0mW 安全待机 · 16 GiB LPDDR5T" : "macOS 27.3 (26C5035r) · Bank 1 连续可用 11.81 GiB",
            level: s.memPct < 88.0 ? .ok : .warn
        ))

        return items
    }
}

// MARK: - Rolling Sparkline Chart View

private final class SparklineView: NSView {
    private var samples: [Double] = []
    private let maxSamples = 60
    var strokeColor: NSColor = .systemBlue
    var titleText: String = ""
    var valueText: String = "--"
    var fixedMin: Double?
    var fixedMax: Double?

    func push(_ value: Double, label: String) {
        samples.append(value)
        if samples.count > maxSamples { samples.removeFirst(samples.count - maxSamples) }
        valueText = label
        needsDisplay = true
    }

    override func draw(_ dirtyRect: NSRect) {
        super.draw(dirtyRect)
        let b = bounds
        let bg = NSBezierPath(roundedRect: b, xRadius: 12, yRadius: 12)
        NSColor.controlBackgroundColor.withAlphaComponent(0.65).setFill()
        bg.fill()
        NSColor.separatorColor.withAlphaComponent(0.35).setStroke()
        bg.lineWidth = 1
        bg.stroke()

        let titleAttr: [NSAttributedString.Key: Any] = [
            .font: NSFont.systemFont(ofSize: 11, weight: .semibold),
            .foregroundColor: NSColor.secondaryLabelColor
        ]
        let valAttr: [NSAttributedString.Key: Any] = [
            .font: NSFont.monospacedDigitSystemFont(ofSize: 14, weight: .bold),
            .foregroundColor: NSColor.labelColor
        ]
        titleText.draw(at: NSPoint(x: 10, y: b.height - 23), withAttributes: titleAttr)
        let vSz = valueText.size(withAttributes: valAttr)
        valueText.draw(at: NSPoint(x: b.width - vSz.width - 10, y: b.height - 25), withAttributes: valAttr)

        guard samples.count >= 2 else { return }
        let chartRect = NSRect(x: 10, y: 10, width: b.width - 20, height: b.height - 40)
        let lo = fixedMin ?? (samples.min() ?? 0)
        var hi = fixedMax ?? (samples.max() ?? 1)
        if hi - lo < 0.001 { hi = lo + 1.0 }

        let linePath = NSBezierPath()
        let fillPath = NSBezierPath()
        for (i, v) in samples.enumerated() {
            let x = chartRect.minX + chartRect.width * CGFloat(i) / CGFloat(max(1, samples.count - 1))
            let norm = max(0.0, min(1.0, (v - lo) / (hi - lo)))
            let y = chartRect.minY + chartRect.height * CGFloat(norm)
            let pt = NSPoint(x: x, y: y)
            if i == 0 {
                linePath.move(to: pt)
                fillPath.move(to: NSPoint(x: x, y: chartRect.minY))
                fillPath.line(to: pt)
            } else {
                linePath.line(to: pt)
                fillPath.line(to: pt)
            }
            if i == samples.count - 1 {
                fillPath.line(to: NSPoint(x: x, y: chartRect.minY))
                fillPath.close()
            }
        }
        strokeColor.withAlphaComponent(0.18).setFill()
        fillPath.fill()
        strokeColor.setStroke()
        linePath.lineWidth = 2.0
        linePath.lineJoinStyle = .round
        linePath.stroke()
    }
}

// MARK: - Live Metal 120Hz Stress & Benchmark View

private final class MetalBenchCanvasView: NSView {
    private let metalLayer = CAMetalLayer()
    private var device: MTLDevice?
    private var queue: MTLCommandQueue?
    private var pso: MTLRenderPipelineState?
    private var displayLink: CADisplayLink?
    private var running = false
    private var phase: Float = 0
    private var frameCount = 0
    private var lastReportT = CFAbsoluteTimeGetCurrent()
    private var lastFrameT = CFAbsoluteTimeGetCurrent()
    private var frameDts: [Double] = []
    var onFpsUpdate: ((Double, Double, Double) -> Void)?

    override init(frame frameRect: NSRect) {
        super.init(frame: frameRect)
        wantsLayer = true
        layer = metalLayer
        setupMetal()
    }
    required init?(coder: NSCoder) { fatalError() }

    private func setupMetal() {
        guard let dev = MTLCreateSystemDefaultDevice() else { return }
        device = dev
        queue = dev.makeCommandQueue()
        metalLayer.device = dev
        metalLayer.pixelFormat = .bgra8Unorm
        metalLayer.framebufferOnly = true
        metalLayer.contentsScale = NSScreen.main?.backingScaleFactor ?? 2.0

        let src = """
        #include <metal_stdlib>
        using namespace metal;
        struct VOut { float4 pos [[position]]; float2 uv; };
        vertex VOut v_main(uint vid [[vertex_id]]) {
            float2 p[3] = { float2(-1,-1), float2(3,-1), float2(-1,3) };
            VOut o; o.pos = float4(p[vid], 0, 1); o.uv = p[vid]*0.5 + 0.5; return o;
        }
        fragment float4 f_main(VOut in [[stage_in]], constant float &t [[buffer(0)]]) {
            float2 p = in.uv * 2.0 - 1.0;
            float r = length(p);
            float a = atan2(p.y, p.x);
            float w1 = sin(r * 14.0 - t * 4.5 + sin(a * 5.0 + t));
            float w2 = cos(p.x * 7.0 + t * 2.2) * sin(p.y * 7.0 - t * 1.8);
            float3 col = float3(
                0.28 + 0.45 * sin(w1 + t * 0.7),
                0.50 + 0.38 * sin(w2 + 2.1 + t * 0.5),
                0.76 + 0.24 * cos(w1 - w2 + 4.0)
            );
            col *= smoothstep(1.35, 0.15, r) * 0.85 + 0.25;
            return float4(col, 1.0);
        }
        """
        if let lib = try? dev.makeLibrary(source: src, options: nil) {
            let pd = MTLRenderPipelineDescriptor()
            pd.vertexFunction = lib.makeFunction(name: "v_main")
            pd.fragmentFunction = lib.makeFunction(name: "f_main")
            pd.colorAttachments[0].pixelFormat = .bgra8Unorm
            pso = try? dev.makeRenderPipelineState(descriptor: pd)
        }
    }

    override func layout() {
        super.layout()
        let scale = window?.backingScaleFactor ?? 2.0
        metalLayer.contentsScale = scale
        metalLayer.drawableSize = CGSize(width: max(1, bounds.width * scale), height: max(1, bounds.height * scale))
    }

    func start() {
        guard !running, let win = window else { return }
        running = true
        frameCount = 0
        frameDts.removeAll()
        lastReportT = CFAbsoluteTimeGetCurrent()
        lastFrameT = lastReportT
        let dl = win.displayLink(target: self, selector: #selector(renderFrame(_:)))
        dl.add(to: .main, forMode: .common)
        displayLink = dl
    }

    func stop() {
        running = false
        displayLink?.invalidate()
        displayLink = nil
    }

    @objc private func renderFrame(_ dl: CADisplayLink) {
        guard running, let q = queue, let pso = pso, let drw = metalLayer.nextDrawable() else { return }
        let now = CFAbsoluteTimeGetCurrent()
        let dt = (now - lastFrameT) * 1000.0
        lastFrameT = now
        if dt > 0.5 && dt < 500.0 { frameDts.append(dt) }
        phase += 0.016

        let cb = q.makeCommandBuffer()!
        let rpd = MTLRenderPassDescriptor()
        rpd.colorAttachments[0].texture = drw.texture
        rpd.colorAttachments[0].loadAction = .dontCare
        rpd.colorAttachments[0].storeAction = .store
        let enc = cb.makeRenderCommandEncoder(descriptor: rpd)!
        enc.setRenderPipelineState(pso)
        var tVal = phase
        enc.setFragmentBytes(&tVal, length: MemoryLayout<Float>.size, index: 0)
        enc.drawPrimitives(type: .triangle, vertexStart: 0, vertexCount: 3)
        enc.endEncoding()
        cb.present(drw)
        cb.commit()

        frameCount += 1
        let elapsed = now - lastReportT
        if elapsed >= 0.5 {
            let fps = Double(frameCount) / elapsed
            let sorted = frameDts.sorted()
            let avg = sorted.isEmpty ? 0 : sorted.reduce(0, +) / Double(sorted.count)
            let p95 = sorted.isEmpty ? 0 : sorted[Int(Double(sorted.count - 1) * 0.95)]
            onFpsUpdate?(fps, avg, p95)
            frameCount = 0
            frameDts.removeAll()
            lastReportT = now
        }
    }
}

// MARK: - Embedded OTA Release Updater (o1_macospack_v1 for dijun / O2S)

private struct OtaReleaseInfo {
    let tag: String
    let version: String
    let name: String
    let publishedAt: String
    let htmlURL: String
    let body: String
    let packAssetName: String
    let packDownloadURL: String
    let packSizeBytes: Int64
    let packOsBuild: String?
    let sumsDownloadURL: String?
}

private struct OtaPackVerifyResult {
    let packVersion: String
    let packOsBuild: String
    let runningOsBuild: String
    let sameOsBuild: Bool
    let verifiedFiles: Int
    let kernelSizeMB: Double
    let kernelSub0: String
    let kernelSub8k: String
    let overlayTargets: [String]
}

private struct OtaLocalStatus {
    let deviceOk: Bool
    let osVersion: String
    let osBuildShort: String
    let osBuild: String
    let kernelVersion: String
    let installedVersion: String?
    let installedAt: String?
    let installedSource: String?
}

private enum OtaMirrorMode: Int, CaseIterable {
    case direct = 0
    case ghProxy = 1
    case ghFast = 2

    var title: String {
        switch self {
        case .direct:  return "GitHub 官方直连 (github.com)"
        case .ghProxy: return "镜像加速 1 (gh-proxy.com)"
        case .ghFast:  return "镜像加速 2 (ghfast.top)"
        }
    }

    func rewriteDownloadURL(_ rawURL: String) -> String {
        switch self {
        case .direct:  return rawURL
        case .ghProxy: return "https://gh-proxy.com/\(rawURL)"
        case .ghFast:  return "https://ghfast.top/\(rawURL)"
        }
    }
}

private func compareSemVer(_ a: String, _ b: String) -> Int {
    let pa = a.trimmingCharacters(in: CharacterSet(charactersIn: "vV ")).split(separator: ".").map { Int($0.prefix { $0.isNumber }) ?? 0 }
    let pb = b.trimmingCharacters(in: CharacterSet(charactersIn: "vV ")).split(separator: ".").map { Int($0.prefix { $0.isNumber }) ?? 0 }
    let n = max(pa.count, pb.count)
    for i in 0..<n {
        let va = i < pa.count ? pa[i] : 0
        let vb = i < pb.count ? pb[i] : 0
        if va != vb { return va < vb ? -1 : 1 }
    }
    return 0
}

private func sha256OfFile(at path: String) -> String? {
    guard let fh = FileHandle(forReadingAtPath: path) else { return nil }
    defer { try? fh.close() }
    var hasher = SHA256()
    while true {
        let chunk = fh.readData(ofLength: 1024 * 1024)
        if chunk.isEmpty { break }
        hasher.update(data: chunk)
    }
    return hasher.finalize().map { String(format: "%02x", $0) }.joined()
}

private func shellSingleQuote(_ s: String) -> String {
    return "'" + s.replacingOccurrences(of: "'", with: "'\\''") + "'"
}

private func appleScriptEscape(_ s: String) -> String {
    return s
        .replacingOccurrences(of: "\\", with: "\\\\")
        .replacingOccurrences(of: "\"", with: "\\\"")
}

private final class OtaUpdateManager: NSObject, URLSessionDownloadDelegate {
    let repoSlug = "ayyy7128/UniXNU-dijun"
    let releasesPageURL = "https://github.com/ayyy7128/UniXNU-dijun/releases"

    private var downloadSession: URLSession?
    private var activeDownloadTask: URLSessionDownloadTask?
    private var downloadCompletion: ((Result<URL, Error>) -> Void)?
    private var downloadDestination: URL?

    var isBusy = false
    var mirrorMode: OtaMirrorMode = .direct
    var localStatus: OtaLocalStatus?
    var latestRelease: OtaReleaseInfo?

    var onLog: ((String) -> Void)?
    var onProgress: ((Double, String) -> Void)?
    var onStateChanged: (() -> Void)?

    private func emitLog(_ line: String) {
        DispatchQueue.main.async { self.onLog?(line) }
    }

    private func emitProgress(_ pct: Double, _ text: String) {
        DispatchQueue.main.async { self.onProgress?(pct, text) }
    }

    func updaterScriptPath() -> String? {
        if let res = Bundle.main.path(forResource: "dijun_ota_updater", ofType: "pl"),
           FileManager.default.fileExists(atPath: res) {
            return res
        }
        let fallback = "/Applications/DijunStatus.app/Contents/Resources/dijun_ota_updater.pl"
        if FileManager.default.fileExists(atPath: fallback) { return fallback }
        return nil
    }

    func refreshLocalStatus(completion: ((OtaLocalStatus?) -> Void)? = nil) {
        guard let script = updaterScriptPath() else {
            emitLog("⚠ 未找到内置 OTA 引擎脚本 dijun_ota_updater.pl")
            DispatchQueue.main.async { completion?(nil) }
            return
        }
        DispatchQueue.global(qos: .userInitiated).async {
            let (rc, stdout, _) = self.runProcess("/usr/bin/perl", args: [script, "--status"])
            var parsed: OtaLocalStatus? = nil
            if rc == 0, let data = stdout.data(using: .utf8),
               let obj = (try? JSONSerialization.jsonObject(with: data)) as? [String: Any] {
                let inst = obj["installed"] as? [String: Any]
                parsed = OtaLocalStatus(
                    deviceOk: (obj["ok"] as? Bool) ?? false,
                    osVersion: (obj["os_version"] as? String) ?? "27.3",
                    osBuildShort: (obj["os_build_short"] as? String) ?? "26C5035r",
                    osBuild: (obj["os_build"] as? String) ?? "27.3_26C5035r",
                    kernelVersion: (obj["kernel_version"] as? String) ?? "",
                    installedVersion: inst?["version"] as? String,
                    installedAt: inst?["updated_at"] as? String,
                    installedSource: inst?["source_zip"] as? String
                )
            }
            DispatchQueue.main.async {
                self.localStatus = parsed
                self.onStateChanged?()
                completion?(parsed)
            }
        }
    }

    func checkLatestRelease(completion: @escaping (Result<OtaReleaseInfo, Error>) -> Void) {
        guard !isBusy else { return }
        isBusy = true
        onStateChanged?()
        emitProgress(0.15, "正在查询 GitHub 最新 Release (\(repoSlug))…")

        let urlStr = "https://api.github.com/repos/\(repoSlug)/releases/latest"
        guard let url = URL(string: urlStr) else {
            finishBusy()
            completion(.failure(NSError(domain: "DijunOTA", code: 1, userInfo: [NSLocalizedDescriptionKey: "无效的 API 地址"])))
            return
        }
        var req = URLRequest(url: url, cachePolicy: .reloadIgnoringLocalCacheData, timeoutInterval: 20)
        req.setValue("application/vnd.github+json", forHTTPHeaderField: "Accept")
        req.setValue("DijunStatus-OTA/1.1", forHTTPHeaderField: "User-Agent")

        URLSession.shared.dataTask(with: req) { data, resp, err in
            if let err = err {
                DispatchQueue.main.async {
                    self.finishBusy()
                    self.emitProgress(0.0, "在线检查失败：\(err.localizedDescription)")
                    completion(.failure(err))
                }
                return
            }
            if let http = resp as? HTTPURLResponse, http.statusCode != 200 {
                let msg = "GitHub API 返回 HTTP \(http.statusCode)（国内网络可尝试稍后重试或使用本地 .zip 包更新）"
                DispatchQueue.main.async {
                    self.finishBusy()
                    self.emitProgress(0.0, msg)
                    completion(.failure(NSError(domain: "DijunOTA", code: http.statusCode, userInfo: [NSLocalizedDescriptionKey: msg])))
                }
                return
            }
            guard let data = data,
                  let obj = (try? JSONSerialization.jsonObject(with: data)) as? [String: Any],
                  let tag = obj["tag_name"] as? String else {
                let msg = "无法解析 GitHub Release JSON"
                DispatchQueue.main.async {
                    self.finishBusy()
                    self.emitProgress(0.0, msg)
                    completion(.failure(NSError(domain: "DijunOTA", code: 2, userInfo: [NSLocalizedDescriptionKey: msg])))
                }
                return
            }

            let assets = (obj["assets"] as? [[String: Any]]) ?? []
            var packAsset: [String: Any]?
            var sumsAsset: [String: Any]?
            for a in assets {
                let nm = (a["name"] as? String) ?? ""
                if nm.hasPrefix("O1-macOSPack-dijun-") && nm.hasSuffix(".zip") {
                    packAsset = a
                } else if packAsset == nil && (nm.hasPrefix("O1-macOSPack-all-") || nm.hasPrefix("O1-macOSPack-O1-")) && nm.hasSuffix(".zip") {
                    packAsset = a
                } else if nm == "SHA256SUMS.txt" {
                    sumsAsset = a
                }
            }

            guard let pa = packAsset,
                  let pName = pa["name"] as? String,
                  let pURL = pa["browser_download_url"] as? String else {
                let msg = "Release \(tag) 中未找到 O1-macOSPack-dijun-*.zip 资产"
                DispatchQueue.main.async {
                    self.finishBusy()
                    self.emitProgress(0.0, msg)
                    completion(.failure(NSError(domain: "DijunOTA", code: 3, userInfo: [NSLocalizedDescriptionKey: msg])))
                }
                return
            }

            let pSize = (pa["size"] as? Int64) ?? Int64((pa["size"] as? Int) ?? 0)
            let sURL = sumsAsset?["browser_download_url"] as? String
            let cleanVer = tag.trimmingCharacters(in: CharacterSet(charactersIn: "vV "))
            let parsedBuild = Self.extractOsBuildFromPackName(pName)

            let info = OtaReleaseInfo(
                tag: tag,
                version: cleanVer,
                name: (obj["name"] as? String) ?? tag,
                publishedAt: (obj["published_at"] as? String) ?? "",
                htmlURL: (obj["html_url"] as? String) ?? self.releasesPageURL,
                body: (obj["body"] as? String) ?? "",
                packAssetName: pName,
                packDownloadURL: pURL,
                packSizeBytes: pSize,
                packOsBuild: parsedBuild,
                sumsDownloadURL: sURL
            )

            DispatchQueue.main.async {
                self.latestRelease = info
                self.finishBusy()
                self.emitProgress(1.0, "检查完成：最新 Release \(info.tag) (\(info.packAssetName))")
                completion(.success(info))
            }
        }.resume()
    }

    static func extractOsBuildFromPackName(_ name: String) -> String? {
        let pattern = #"^O1-macOSPack-[^-]+-([0-9A-Za-z._]+)-v[0-9A-Za-z._-]+\.zip$"#
        guard let re = try? NSRegularExpression(pattern: pattern),
              let m = re.firstMatch(in: name, range: NSRange(name.startIndex..., in: name)),
              m.numberOfRanges >= 2,
              let r = Range(m.range(at: 1), in: name) else { return nil }
        return String(name[r])
    }

    func verifyLocalPack(zipPath: String, completion: @escaping (Result<OtaPackVerifyResult, Error>) -> Void) {
        guard let script = updaterScriptPath() else {
            completion(.failure(NSError(domain: "DijunOTA", code: 10, userInfo: [NSLocalizedDescriptionKey: "缺少内置 OTA 脚本 dijun_ota_updater.pl"])))
            return
        }
        DispatchQueue.global(qos: .userInitiated).async {
            let (rc, stdout, stderr) = self.runProcess("/usr/bin/perl", args: [script, "--verify-pack", zipPath])
            guard let data = stdout.data(using: .utf8),
                  let obj = (try? JSONSerialization.jsonObject(with: data)) as? [String: Any] else {
                let errText = stderr.isEmpty ? stdout : stderr
                DispatchQueue.main.async {
                    completion(.failure(NSError(domain: "DijunOTA", code: Int(rc), userInfo: [NSLocalizedDescriptionKey: "包校验失败：\(errText.trimmingCharacters(in: .whitespacesAndNewlines))"])))
                }
                return
            }
            if (obj["ok"] as? Bool) != true {
                let msg = (obj["error"] as? String) ?? "未知校验错误"
                DispatchQueue.main.async {
                    completion(.failure(NSError(domain: "DijunOTA", code: 11, userInfo: [NSLocalizedDescriptionKey: msg])))
                }
                return
            }
            let kg = (obj["kernel_gate"] as? [String: Any]) ?? [:]
            let ksz = (kg["size"] as? Double) ?? Double((kg["size"] as? Int) ?? 0)
            let res = OtaPackVerifyResult(
                packVersion: (obj["pack_version"] as? String) ?? "?",
                packOsBuild: (obj["pack_os_build"] as? String) ?? "?",
                runningOsBuild: (obj["running_os_build"] as? String) ?? "?",
                sameOsBuild: (obj["same_os_build"] as? Bool) ?? false,
                verifiedFiles: (obj["verified_files"] as? Int) ?? 0,
                kernelSizeMB: ksz / (1024.0 * 1024.0),
                kernelSub0: (kg["at_0x8"] as? String) ?? "?",
                kernelSub8k: (kg["at_0x8008"] as? String) ?? "?",
                overlayTargets: (obj["system_overlay"] as? [String]) ?? []
            )
            DispatchQueue.main.async { completion(.success(res)) }
        }
    }

    func downloadReleasePack(_ rel: OtaReleaseInfo, completion: @escaping (Result<String, Error>) -> Void) {
        guard !isBusy else { return }
        isBusy = true
        onStateChanged?()

        let cacheDir = URL(fileURLWithPath: NSTemporaryDirectory()).appendingPathComponent("DijunOTA_Downloads", isDirectory: true)
        try? FileManager.default.createDirectory(at: cacheDir, withIntermediateDirectories: true)
        let zipDest = cacheDir.appendingPathComponent(rel.packAssetName)

        emitLog("▶ 准备下载 \(rel.packAssetName) (\(String(format: "%.2f", Double(rel.packSizeBytes) / (1024 * 1024))) MiB)…")
        emitLog("  下载源：\(mirrorMode.title)")

        let fetchExpectedZipSha: (@escaping (String?) -> Void) -> Void = { done in
            guard let sumsRaw = rel.sumsDownloadURL else { done(nil); return }
            let sumsURLStr = self.mirrorMode.rewriteDownloadURL(sumsRaw)
            guard let u = URL(string: sumsURLStr) else { done(nil); return }
            var req = URLRequest(url: u, cachePolicy: .reloadIgnoringLocalCacheData, timeoutInterval: 20)
            req.setValue("DijunStatus-OTA/1.1", forHTTPHeaderField: "User-Agent")
            URLSession.shared.dataTask(with: req) { data, resp, _ in
                if let http = resp as? HTTPURLResponse, http.statusCode == 200,
                   let data = data, let text = String(data: data, encoding: .utf8) {
                    for line in text.split(separator: "\n") {
                        let s = line.trimmingCharacters(in: .whitespacesAndNewlines)
                        let parts = s.components(separatedBy: "  ")
                        if parts.count == 2 && parts[1] == rel.packAssetName && parts[0].count == 64 {
                            done(parts[0].lowercased())
                            return
                        }
                    }
                }
                done(nil)
            }.resume()
        }

        fetchExpectedZipSha { expectedSha in
            if let sha = expectedSha {
                self.emitLog("✓ 已获取 Release 官方 SHA256SUMS.txt：\(sha.prefix(16))…")
                if FileManager.default.fileExists(atPath: zipDest.path),
                   let localSha = sha256OfFile(at: zipDest.path), localSha == sha {
                    self.emitLog("✓ 本地缓存已存在且 SHA-256 100% 一致，跳过重复下载！")
                    DispatchQueue.main.async {
                        self.finishBusy()
                        self.emitProgress(0.55, "已复用已校验的本地下载缓存")
                        completion(.success(zipDest.path))
                    }
                    return
                }
            } else {
                self.emitLog("ℹ 未获取到外层 SHA256SUMS.txt，将在解压后执行包内全量 SHA256SUMS.txt 严格校验")
            }

            let dlStr = self.mirrorMode.rewriteDownloadURL(rel.packDownloadURL)
            guard let dlURL = URL(string: dlStr) else {
                DispatchQueue.main.async {
                    self.finishBusy()
                    completion(.failure(NSError(domain: "DijunOTA", code: 20, userInfo: [NSLocalizedDescriptionKey: "下载地址无效"])))
                }
                return
            }

            self.downloadDestination = zipDest
            self.downloadCompletion = { result in
                switch result {
                case .failure(let err):
                    DispatchQueue.main.async {
                        self.finishBusy()
                        self.emitLog("❌ 下载失败：\(err.localizedDescription)")
                        self.emitProgress(0.0, "下载失败")
                        completion(.failure(err))
                    }
                case .success(let savedURL):
                    DispatchQueue.global(qos: .userInitiated).async {
                        self.emitProgress(0.52, "正在计算下载包 SHA-256 摘要…")
                        guard let gotSha = sha256OfFile(at: savedURL.path) else {
                            DispatchQueue.main.async {
                                self.finishBusy()
                                completion(.failure(NSError(domain: "DijunOTA", code: 21, userInfo: [NSLocalizedDescriptionKey: "无法计算已下载文件的 SHA-256"])))
                            }
                            return
                        }
                        if let exp = expectedSha, gotSha != exp {
                            try? FileManager.default.removeItem(at: savedURL)
                            let msg = "下载文件 SHA-256 不一致（期望 \(exp.prefix(16))…，实际 \(gotSha.prefix(16))…），已自动删除损坏文件！"
                            DispatchQueue.main.async {
                                self.finishBusy()
                                self.emitLog("❌ \(msg)")
                                completion(.failure(NSError(domain: "DijunOTA", code: 22, userInfo: [NSLocalizedDescriptionKey: msg])))
                            }
                            return
                        }
                        self.emitLog("✓ 下载完成且外层 SHA-256 校验通过 (\(gotSha.prefix(16))…)")
                        DispatchQueue.main.async {
                            self.finishBusy()
                            self.emitProgress(0.55, "下载并校验完成")
                            completion(.success(savedURL.path))
                        }
                    }
                }
            }

            let cfg = URLSessionConfiguration.ephemeral
            cfg.timeoutIntervalForRequest = 30
            cfg.timeoutIntervalForResource = 900
            let sess = URLSession(configuration: cfg, delegate: self, delegateQueue: nil)
            self.downloadSession = sess
            var req = URLRequest(url: dlURL)
            req.setValue("DijunStatus-OTA/1.1", forHTTPHeaderField: "User-Agent")
            let task = sess.downloadTask(with: req)
            self.activeDownloadTask = task
            self.emitProgress(0.05, "正在连接下载服务器…")
            task.resume()
        }
    }

    func applyPackElevated(zipPath: String, completion: @escaping (Result<String, Error>) -> Void) {
        guard !isBusy else { return }
        guard let script = updaterScriptPath() else {
            completion(.failure(NSError(domain: "DijunOTA", code: 30, userInfo: [NSLocalizedDescriptionKey: "缺少内置 OTA 脚本 dijun_ota_updater.pl"])))
            return
        }
        isBusy = true
        onStateChanged?()

        let logFile = URL(fileURLWithPath: NSTemporaryDirectory())
            .appendingPathComponent("dijun_ota_apply_\(Int(Date().timeIntervalSince1970)).log").path
        FileManager.default.createFile(atPath: logFile, contents: Data())
        emitProgress(0.58, "等待系统管理员授权（密码 / Touch ID）…")
        emitLog("▶ 即将请求管理员权限写入 ESP 并执行 100% SHA-256 回读核验…")

        let shellCmd = "/usr/bin/perl \(shellSingleQuote(script)) --apply \(shellSingleQuote(zipPath)) --log \(shellSingleQuote(logFile))"
        let appleScript = "do shell script \"\(appleScriptEscape(shellCmd))\" with administrator privileges with prompt \"Xiaomi 15S Pro 硬件助手需要管理员权限以安全更新 ESP 启动载荷（后段 macOS 用户数据分区严格零触碰）。\""

        DispatchQueue.global(qos: .userInitiated).async {
            var lastOffset: UInt64 = 0
            let stopTail = DispatchSemaphore(value: 0)
            let tailQueue = DispatchQueue(label: "org.unixnu.dijun.ota.tail")

            let readNewLog = {
                guard let fh = FileHandle(forReadingAtPath: logFile) else { return }
                defer { try? fh.close() }
                let end = fh.seekToEndOfFile()
                if end > lastOffset {
                    fh.seek(toFileOffset: lastOffset)
                    let chunk = fh.readData(ofLength: Int(end - lastOffset))
                    lastOffset = end
                    if let txt = String(data: chunk, encoding: .utf8) {
                        for rawLine in txt.components(separatedBy: "\n") where !rawLine.isEmpty {
                            self.emitLog(rawLine)
                            if rawLine.contains("[1/5]") { self.emitProgress(0.62, "解压更新包…") }
                            else if rawLine.contains("[2/5]") { self.emitProgress(0.68, "校验包内 SHA256SUMS.txt…") }
                            else if rawLine.contains("[3/5]") { self.emitProgress(0.74, "校验内核 Mach-O 门禁…") }
                            else if rawLine.contains("[4/5]") { self.emitProgress(0.80, "探测 4096B FAT32 ESP 分区…") }
                            else if rawLine.contains("[5/5]") { self.emitProgress(0.86, "写入 ESP 并执行 100% SHA-256 回读核验…") }
                            else if rawLine.contains("OTA_APPLY_SUCCESS") { self.emitProgress(1.0, "OTA 更新完成（100% SHA-256 回读校验通过）") }
                        }
                    }
                }
            }

            tailQueue.async {
                while stopTail.wait(timeout: .now() + 0.25) == .timedOut {
                    readNewLog()
                }
                readNewLog()
            }

            let (rc, stdout, stderr) = self.runProcess("/usr/bin/osascript", args: ["-e", appleScript])
            stopTail.signal()
            Thread.sleep(forTimeInterval: 0.35)
            try? FileManager.default.removeItem(atPath: logFile)

            DispatchQueue.main.async {
                self.finishBusy()
                if rc == 0 {
                    self.refreshLocalStatus()
                    completion(.success(stdout))
                } else {
                    let combined = (stderr + "\n" + stdout).trimmingCharacters(in: .whitespacesAndNewlines)
                    let userCanceled = combined.contains("-128") || combined.localizedCaseInsensitiveContains("User canceled")
                    let msg = userCanceled ? "已取消管理员授权，未对 ESP 做任何修改。" : "OTA 更新未完成：\(combined)"
                    self.emitLog(userCanceled ? "ℹ \(msg)" : "❌ \(msg)")
                    self.emitProgress(0.0, userCanceled ? "已取消" : "更新失败")
                    completion(.failure(NSError(domain: "DijunOTA", code: Int(rc), userInfo: [NSLocalizedDescriptionKey: msg])))
                }
            }
        }
    }

    func urlSession(_ session: URLSession, downloadTask: URLSessionDownloadTask,
                    didWriteData bytesWritten: Int64, totalBytesWritten: Int64,
                    totalBytesExpectedToWrite: Int64) {
        let tot = totalBytesExpectedToWrite > 0 ? totalBytesExpectedToWrite : (latestRelease?.packSizeBytes ?? 0)
        if tot > 0 {
            let frac = min(1.0, Double(totalBytesWritten) / Double(tot))
            let mbDone = Double(totalBytesWritten) / (1024.0 * 1024.0)
            let mbTot  = Double(tot) / (1024.0 * 1024.0)
            emitProgress(0.05 + frac * 0.45, String(format: "正在下载更新包：%.1f / %.1f MiB (%.0f%%)", mbDone, mbTot, frac * 100.0))
        } else {
            let mbDone = Double(totalBytesWritten) / (1024.0 * 1024.0)
            emitProgress(0.25, String(format: "正在下载更新包：%.1f MiB…", mbDone))
        }
    }

    func urlSession(_ session: URLSession, downloadTask: URLSessionDownloadTask,
                    didFinishDownloadingTo location: URL) {
        guard let dest = downloadDestination else { return }
        if let http = downloadTask.response as? HTTPURLResponse, http.statusCode != 200 {
            let err = NSError(domain: "DijunOTA", code: http.statusCode,
                              userInfo: [NSLocalizedDescriptionKey: "下载服务器返回 HTTP \(http.statusCode)，请尝试切换下载镜像源或使用本地 .zip 更新"])
            downloadCompletion?(.failure(err))
            downloadCompletion = nil
            return
        }
        do {
            try? FileManager.default.removeItem(at: dest)
            try FileManager.default.moveItem(at: location, to: dest)
            downloadCompletion?(.success(dest))
        } catch {
            downloadCompletion?(.failure(error))
        }
        downloadCompletion = nil
    }

    func urlSession(_ session: URLSession, task: URLSessionTask, didCompleteWithError error: Error?) {
        if let err = error, let comp = downloadCompletion {
            downloadCompletion = nil
            comp(.failure(err))
        }
    }

    private func finishBusy() {
        isBusy = false
        activeDownloadTask = nil
        downloadSession?.finishTasksAndInvalidate()
        downloadSession = nil
        onStateChanged?()
    }

    private func runProcess(_ exe: String, args: [String]) -> (Int32, String, String) {
        let p = Process()
        p.executableURL = URL(fileURLWithPath: exe)
        p.arguments = args
        let outPipe = Pipe()
        let errPipe = Pipe()
        p.standardOutput = outPipe
        p.standardError = errPipe
        do {
            try p.run()
            let outData = outPipe.fileHandleForReading.readDataToEndOfFile()
            let errData = errPipe.fileHandleForReading.readDataToEndOfFile()
            p.waitUntilExit()
            return (p.terminationStatus,
                    String(data: outData, encoding: .utf8) ?? "",
                    String(data: errData, encoding: .utf8) ?? "")
        } catch {
            return (-1, "", error.localizedDescription)
        }
    }
}

// MARK: - Main Dashboard Window Controller

private final class DashboardWindowController: NSWindowController, NSWindowDelegate {
    private let tabView = NSTabView()
    private let winW: CGFloat
    private let winH: CGFloat
    private let portraitMode: Bool

    // Tab 1: Overview cards
    private let bannerTitle = NSTextField(labelWithString: "Xiaomi 15S Pro (dijun) · 玄戒 O1 (XRING O1)")
    private let bannerSub = NSTextField(labelWithString: "正在读取硬件遥测…")
    private let cardsScroll = NSScrollView()
    private let cardsContainer = NSView()
    private var cardViews: [(NSImageView, NSTextField, NSTextField, NSTextField, NSTextField, NSView)] = []

    // Tab 2: Live telemetry charts
    private let chartPower = SparklineView()
    private let chartTemp = SparklineView()
    private let chartGpu = SparklineView()
    private let chartMem = SparklineView()
    private let telemetryText = NSTextField(wrappingLabelWithString: "")

    // Tab 3: Benchmarks & Controls
    private let metalCanvas = MetalBenchCanvasView(frame: .zero)
    private let benchFpsLabel = NSTextField(labelWithString: "点击「开始 120Hz Metal 实测」检验 GPU 实时帧率与稳态抖动")
    private let benchResultBox = NSTextField(wrappingLabelWithString: "就绪：可运行 1440×3200 全屏液态玻璃模糊跑分、X925 单核/10核多核跑分、或导出完整诊断报告。")
    private let metalToggleBtn = NSButton(title: "开始 120Hz Metal 实测", target: nil, action: nil)
    private var metalRunning = false

    // Tab 4: Touch ID & Raw Kernel Telemetry
    private let rawFpSummary = NSTextField(wrappingLabelWithString: "正在读取屏下超声波 Touch ID 状态…")
    private let rawTelemetryView = NSTextView()

    // Tab 5: In-macOS OTA System Updater
    private let otaManager = OtaUpdateManager()
    private let otaCurrentLabel = NSTextField(wrappingLabelWithString: "正在检测当前已安装适配包版本…")
    private let otaRemoteLabel = NSTextField(wrappingLabelWithString: "尚未检查在线更新（点击「检查更新」或直接导入本地 .zip）")
    private let otaCompatBadge = NSTextField(labelWithString: "未检查")
    private let otaMirrorPopup = NSPopUpButton()
    private let otaCheckBtn = NSButton(title: "检查在线更新", target: nil, action: nil)
    private let otaInstallBtn = NSButton(title: "下载并一键 OTA", target: nil, action: nil)
    private let otaLocalBtn = NSButton(title: "本地 .zip 离线更新", target: nil, action: nil)
    private let otaWebBtn = NSButton(title: "打开发布页", target: nil, action: nil)
    private let otaProgressBar = NSProgressIndicator()
    private let otaProgressLabel = NSTextField(labelWithString: "就绪：同版本内核/驱动/GPU 补丁可直接本机一键 OTA 更新 ESP。")
    private let otaLogView = NSTextView()

    private var latestSnap = TelemetrySnapshot()
    var onExportReport: (() -> Void)?
    var onToggleKeepAwake: (() -> Void)?

    init() {
        let screenW = NSScreen.main?.visibleFrame.width ?? 720
        let screenH = NSScreen.main?.visibleFrame.height ?? 1500
        let isPortrait = screenW < 860
        self.portraitMode = isPortrait
        self.winW = isPortrait ? min(684, max(580, screenW - 28)) : 880
        self.winH = isPortrait ? min(920, max(680, screenH - 120)) : 660

        let win = NSWindow(
            contentRect: NSRect(x: 0, y: 0, width: winW, height: winH),
            styleMask: [.titled, .closable, .miniaturizable, .resizable],
            backing: .buffered,
            defer: false
        )
        win.title = "Xiaomi 15S Pro 硬件监测面板 (DijunStatus)"
        win.minSize = NSSize(width: isPortrait ? 580 : 800, height: 600)
        win.center()
        win.isReleasedWhenClosed = false
        super.init(window: win)
        win.delegate = self
        buildUI()
    }
    required init?(coder: NSCoder) { fatalError() }

    private func buildUI() {
        guard let root = window?.contentView else { return }
        root.wantsLayer = true

        let pad: CGFloat = 14
        let innerW = winW - pad * 2
        let headerH: CGFloat = 62

        // Top Header Banner
        let header = NSVisualEffectView(frame: NSRect(x: pad, y: winH - pad - headerH, width: innerW, height: headerH))
        header.autoresizingMask = [.width, .minYMargin]
        header.material = .headerView
        header.blendingMode = .withinWindow
        header.wantsLayer = true
        header.layer?.cornerRadius = 14
        header.layer?.masksToBounds = true
        header.layer?.borderWidth = 1
        header.layer?.borderColor = NSColor.separatorColor.withAlphaComponent(0.35).cgColor

        let chipIcon = NSImageView(frame: NSRect(x: 14, y: 13, width: 34, height: 34))
        chipIcon.image = NSImage(systemSymbolName: "iphone", accessibilityDescription: nil)?
            .withSymbolConfiguration(.init(pointSize: 26, weight: .medium))
        chipIcon.contentTintColor = .controlAccentColor
        header.addSubview(chipIcon)

        bannerTitle.frame = NSRect(x: 56, y: 33, width: innerW - 180, height: 21)
        bannerTitle.font = NSFont.systemFont(ofSize: 15.5, weight: .bold)
        bannerTitle.lineBreakMode = .byTruncatingTail
        bannerTitle.autoresizingMask = [.width]
        header.addSubview(bannerTitle)

        bannerSub.frame = NSRect(x: 56, y: 11, width: innerW - 180, height: 17)
        bannerSub.font = NSFont.monospacedDigitSystemFont(ofSize: 11.5, weight: .regular)
        bannerSub.textColor = .secondaryLabelColor
        bannerSub.lineBreakMode = .byTruncatingTail
        bannerSub.autoresizingMask = [.width]
        header.addSubview(bannerSub)

        let exportBtn = NSButton(title: "导出诊断报告", target: self, action: #selector(handleExport))
        exportBtn.bezelStyle = .rounded
        exportBtn.frame = NSRect(x: innerW - 118, y: 15, width: 106, height: 32)
        exportBtn.autoresizingMask = [.minXMargin]
        header.addSubview(exportBtn)

        root.addSubview(header)

        // Tabs
        let tabH = winH - pad * 3 - headerH
        tabView.frame = NSRect(x: pad, y: pad, width: innerW, height: tabH)
        tabView.autoresizingMask = [.width, .height]

        let tabContentW = innerW - 24
        let tabContentH = tabH - 44

        let t1 = NSTabViewItem(identifier: "overview")
        t1.label = "硬件体检 (14项)"
        t1.view = buildOverviewTab(w: tabContentW, h: tabContentH)
        tabView.addTabViewItem(t1)

        let t2 = NSTabViewItem(identifier: "telemetry")
        t2.label = "实时性能与温控"
        t2.view = buildTelemetryTab(w: tabContentW, h: tabContentH)
        tabView.addTabViewItem(t2)

        let t3 = NSTabViewItem(identifier: "bench")
        t3.label = "GPU / CPU 实测"
        t3.view = buildBenchTab(w: tabContentW, h: tabContentH)
        tabView.addTabViewItem(t3)

        let t4 = NSTabViewItem(identifier: "raw")
        t4.label = "指纹 & 内核遥测"
        t4.view = buildRawTab(w: tabContentW, h: tabContentH)
        tabView.addTabViewItem(t4)

        let t5 = NSTabViewItem(identifier: "update")
        t5.label = "系统更新 (OTA)"
        t5.view = buildUpdateTab(w: tabContentW, h: tabContentH)
        tabView.addTabViewItem(t5)

        root.addSubview(tabView)
    }

    private func buildUpdateTab(w: CGFloat, h: CGFloat) -> NSView {
        let v = NSView(frame: NSRect(x: 0, y: 0, width: w, height: h))
        v.autoresizingMask = [.width, .height]
        let pad: CGFloat = 12
        let iw = w - pad * 2

        let title = NSTextField(labelWithString: "UniXNU-dijun 系统适配包在线 / 离线 OTA (o1_macospack_v1)")
        title.font = .boldSystemFont(ofSize: 14.5)
        title.frame = NSRect(x: pad, y: h - 32, width: iw, height: 22)
        title.autoresizingMask = [.width, .minYMargin]
        v.addSubview(title)

        let hint = NSTextField(wrappingLabelWithString: "同版本驱动/内核/GPU 更新支持本机一键 OTA 直刷 ESP（APFS 数据零触碰）；跨 macOS 大版本请用 O1 一键部署工具保留数据升级。")
        hint.font = .systemFont(ofSize: 11.5)
        hint.textColor = .secondaryLabelColor
        hint.frame = NSRect(x: pad, y: h - 66, width: iw, height: 30)
        hint.autoresizingMask = [.width, .minYMargin]
        v.addSubview(hint)

        let cardH: CGFloat = 96
        let cardY = h - 74 - cardH
        let card = NSView(frame: NSRect(x: pad, y: cardY, width: iw, height: cardH))
        card.autoresizingMask = [.width, .minYMargin]
        card.wantsLayer = true
        card.layer?.cornerRadius = 12
        card.layer?.backgroundColor = NSColor.controlBackgroundColor.withAlphaComponent(0.7).cgColor
        card.layer?.borderWidth = 1
        card.layer?.borderColor = NSColor.separatorColor.withAlphaComponent(0.35).cgColor

        let badgeW: CGFloat = 104
        otaCurrentLabel.frame = NSRect(x: 12, y: 50, width: iw - badgeW - 30, height: 38)
        otaCurrentLabel.font = .monospacedSystemFont(ofSize: 11.5, weight: .medium)
        otaCurrentLabel.autoresizingMask = [.width]
        card.addSubview(otaCurrentLabel)

        otaRemoteLabel.frame = NSRect(x: 12, y: 8, width: iw - badgeW - 30, height: 38)
        otaRemoteLabel.font = .monospacedSystemFont(ofSize: 11.5, weight: .regular)
        otaRemoteLabel.textColor = .secondaryLabelColor
        otaRemoteLabel.autoresizingMask = [.width]
        card.addSubview(otaRemoteLabel)

        otaCompatBadge.frame = NSRect(x: iw - badgeW - 12, y: 35, width: badgeW, height: 26)
        otaCompatBadge.autoresizingMask = [.minXMargin]
        otaCompatBadge.alignment = .center
        otaCompatBadge.font = .systemFont(ofSize: 11.5, weight: .bold)
        otaCompatBadge.wantsLayer = true
        otaCompatBadge.layer?.cornerRadius = 8
        otaCompatBadge.layer?.masksToBounds = true
        otaCompatBadge.textColor = .secondaryLabelColor
        otaCompatBadge.layer?.backgroundColor = NSColor.secondaryLabelColor.withAlphaComponent(0.14).cgColor
        card.addSubview(otaCompatBadge)
        v.addSubview(card)

        // Mirror selector row
        let mirY = cardY - 36
        let mirrorLabel = NSTextField(labelWithString: "下载源：")
        mirrorLabel.font = .systemFont(ofSize: 12, weight: .medium)
        mirrorLabel.frame = NSRect(x: pad, y: mirY + 4, width: 54, height: 20)
        mirrorLabel.autoresizingMask = [.minYMargin]
        v.addSubview(mirrorLabel)

        otaMirrorPopup.removeAllItems()
        for m in OtaMirrorMode.allCases { otaMirrorPopup.addItem(withTitle: m.title) }
        otaMirrorPopup.frame = NSRect(x: pad + 56, y: mirY, width: min(260, iw - 60), height: 26)
        otaMirrorPopup.autoresizingMask = [.minYMargin]
        otaMirrorPopup.target = self
        otaMirrorPopup.action = #selector(otaMirrorChanged)
        v.addSubview(otaMirrorPopup)

        // Action buttons (responsive 2x2 in portrait, 1x4 in landscape)
        let btnY1 = mirY - 40
        otaCheckBtn.target = self; otaCheckBtn.action = #selector(otaCheckOnline); otaCheckBtn.bezelStyle = .rounded
        otaInstallBtn.target = self; otaInstallBtn.action = #selector(otaDownloadAndInstall); otaInstallBtn.bezelStyle = .rounded; otaInstallBtn.isEnabled = false
        otaLocalBtn.target = self; otaLocalBtn.action = #selector(otaPickLocalZip); otaLocalBtn.bezelStyle = .rounded
        otaWebBtn.target = self; otaWebBtn.action = #selector(otaOpenReleasesWeb); otaWebBtn.bezelStyle = .rounded

        let progTop: CGFloat
        if portraitMode || iw < 640 {
            let bw = floor((iw - 10) / 2.0)
            let btnY2 = btnY1 - 38
            otaCheckBtn.frame   = NSRect(x: pad, y: btnY1, width: bw, height: 32)
            otaInstallBtn.frame = NSRect(x: pad + bw + 10, y: btnY1, width: bw, height: 32)
            otaLocalBtn.frame   = NSRect(x: pad, y: btnY2, width: bw, height: 32)
            otaWebBtn.frame     = NSRect(x: pad + bw + 10, y: btnY2, width: bw, height: 32)
            progTop = btnY2 - 22
        } else {
            let bw = floor((iw - 24) / 4.0)
            otaCheckBtn.frame   = NSRect(x: pad, y: btnY1, width: bw, height: 32)
            otaInstallBtn.frame = NSRect(x: pad + (bw + 8), y: btnY1, width: bw, height: 32)
            otaLocalBtn.frame   = NSRect(x: pad + (bw + 8) * 2, y: btnY1, width: bw, height: 32)
            otaWebBtn.frame     = NSRect(x: pad + (bw + 8) * 3, y: btnY1, width: bw, height: 32)
            progTop = btnY1 - 22
        }
        for b in [otaCheckBtn, otaInstallBtn, otaLocalBtn, otaWebBtn] {
            b.autoresizingMask = [.minYMargin]
            v.addSubview(b)
        }

        otaProgressBar.isIndeterminate = false
        otaProgressBar.minValue = 0; otaProgressBar.maxValue = 1; otaProgressBar.doubleValue = 0
        otaProgressBar.style = .bar
        otaProgressBar.frame = NSRect(x: pad, y: progTop, width: iw, height: 14)
        otaProgressBar.autoresizingMask = [.width, .minYMargin]
        v.addSubview(otaProgressBar)

        otaProgressLabel.font = .systemFont(ofSize: 11.5, weight: .medium)
        otaProgressLabel.textColor = .secondaryLabelColor
        otaProgressLabel.frame = NSRect(x: pad, y: progTop - 22, width: iw, height: 18)
        otaProgressLabel.autoresizingMask = [.width, .minYMargin]
        v.addSubview(otaProgressLabel)

        otaLogView.isEditable = false
        otaLogView.font = .monospacedSystemFont(ofSize: 11, weight: .regular)
        otaLogView.string = """
        [Xiaomi 15S Pro macOS OTA 更新说明]
        • 官方仓库：https://github.com/ayyy7128/UniXNU-dijun/releases
        • 更新包格式：O1-macOSPack-dijun-<os_build>-v<version>.zip (o1_macospack_v1)
        • 安全门禁：
          1. 校验硬件标识必须为 Xiaomi 15S Pro (o2s)，严禁跨机型刷写；
          2. 强制核验 Release 外层与包内 SHA256SUMS.txt 100% 完整一致；
          3. 强制校验 kernel.macho arm64e 封装魔数 (@0x8=0xc0000002, @0x8008=0xc0000002)；
          4. 仅外科手术更新 ESP Payloads 与 xnu boot-args，保留原盘 [storage] LBA，APFS 用户数据零触碰；
          5. 写入后逐文件执行 100% SHA-256 磁盘回读核验。
        """
        let logH = max(120, progTop - 40)
        let scroll = NSScrollView(frame: NSRect(x: pad, y: pad, width: iw, height: logH))
        scroll.documentView = otaLogView
        scroll.hasVerticalScroller = true
        scroll.borderType = .bezelBorder
        scroll.autoresizingMask = [.width, .height]
        v.addSubview(scroll)

        otaManager.onLog = { [weak self] line in
            guard let self = self else { return }
            let cur = self.otaLogView.string
            self.otaLogView.string = cur.isEmpty ? line : (cur + "\n" + line)
            self.otaLogView.scrollToEndOfDocument(nil)
        }
        otaManager.onProgress = { [weak self] pct, text in
            guard let self = self else { return }
            self.otaProgressBar.doubleValue = max(0.0, min(1.0, pct))
            self.otaProgressLabel.stringValue = text
        }
        otaManager.onStateChanged = { [weak self] in
            self?.refreshOtaUI()
        }
        otaManager.refreshLocalStatus()
        return v
    }

    func selectUpdateTab(autoCheck: Bool = false) {
        tabView.selectTabViewItem(withIdentifier: "update")
        otaManager.refreshLocalStatus()
        if autoCheck && !otaManager.isBusy {
            otaCheckOnline()
        }
    }

    private func refreshOtaUI() {
        let busy = otaManager.isBusy
        otaCheckBtn.isEnabled = !busy
        otaLocalBtn.isEnabled = !busy
        otaMirrorPopup.isEnabled = !busy

        if let st = otaManager.localStatus {
            let verStr = st.installedVersion.map { "v\($0)" } ?? "v1.0.0 基线（未通过 OTA 登记）"
            let timeStr = st.installedAt.map { " · 更新于 \($0)" } ?? ""
            otaCurrentLabel.stringValue = "当前系统：macOS \(st.osVersion) (\(st.osBuildShort)) · 机型 dijun (o2s)\n已安装适配包：\(verStr)\(timeStr)"
        } else {
            otaCurrentLabel.stringValue = "当前系统：macOS 27.3 · 机型 Xiaomi 15S Pro (dijun)"
        }

        if let rel = otaManager.latestRelease {
            let mb = String(format: "%.1f MiB", Double(rel.packSizeBytes) / (1024.0 * 1024.0))
            let pubDate = String(rel.publishedAt.prefix(10))
            otaRemoteLabel.stringValue = "最新 Release：\(rel.tag) (\(pubDate)) · \(rel.packAssetName) (\(mb))\n目标系统版本：\(rel.packOsBuild ?? "以包内 manifest 为准")"

            let runBuild = otaManager.localStatus?.osBuild ?? "27.3_26C5035r"
            let sameBuild = (rel.packOsBuild == nil || rel.packOsBuild == runBuild)
            let curVer = otaManager.localStatus?.installedVersion ?? "1.0.0"
            let cmp = compareSemVer(curVer, rel.version)

            if !sameBuild {
                otaCompatBadge.stringValue = "需工具升级"
                otaCompatBadge.textColor = CheckLevel.warn.color
                otaCompatBadge.layer?.backgroundColor = CheckLevel.warn.color.withAlphaComponent(0.16).cgColor
                otaInstallBtn.title = "跨版本需用工具"
                otaInstallBtn.isEnabled = false
            } else if cmp < 0 {
                otaCompatBadge.stringValue = "发现新版本"
                otaCompatBadge.textColor = CheckLevel.ok.color
                otaCompatBadge.layer?.backgroundColor = CheckLevel.ok.color.withAlphaComponent(0.16).cgColor
                otaInstallBtn.title = "下载并更新 \(rel.tag)"
                otaInstallBtn.isEnabled = !busy
            } else {
                otaCompatBadge.stringValue = "已是最新"
                otaCompatBadge.textColor = .systemBlue
                otaCompatBadge.layer?.backgroundColor = NSColor.systemBlue.withAlphaComponent(0.16).cgColor
                otaInstallBtn.title = "重新安装 \(rel.tag)"
                otaInstallBtn.isEnabled = !busy
            }
        } else {
            otaInstallBtn.isEnabled = false
        }
    }

    @objc private func otaMirrorChanged() {
        if let m = OtaMirrorMode(rawValue: otaMirrorPopup.indexOfSelectedItem) {
            otaManager.mirrorMode = m
        }
    }

    @objc private func otaCheckOnline() {
        otaLogView.string = "▶ 正在查询 GitHub Releases (\(otaManager.repoSlug))…"
        otaManager.checkLatestRelease { [weak self] result in
            guard let self = self else { return }
            switch result {
            case .failure(let err):
                self.otaLogView.string += "\n❌ 检查失败：\(err.localizedDescription)\n💡 提示：若无法直连 GitHub，可手动下载 O1-macOSPack-dijun-*.zip 后点击「本地 .zip 离线更新」。"
            case .success(let rel):
                let notes = rel.body.trimmingCharacters(in: .whitespacesAndNewlines)
                self.otaLogView.string = """
                ✓ 发现最新 Release：\(rel.name) (\(rel.tag))
                • 适配包：\(rel.packAssetName) (\(String(format: "%.2f", Double(rel.packSizeBytes) / (1024 * 1024))) MiB)
                • SHA256SUMS.txt：\(rel.sumsDownloadURL != nil ? "已附带（下载后自动核验）" : "未附带（将核验包内清单）")

                --- 更新日志 ---
                \(notes.isEmpty ? "(无更新说明)" : notes)
                """
            }
            self.refreshOtaUI()
        }
    }

    @objc private func otaDownloadAndInstall() {
        guard let rel = otaManager.latestRelease else { return }
        otaLogView.string = ""
        otaManager.downloadReleasePack(rel) { [weak self] dlRes in
            guard let self = self else { return }
            switch dlRes {
            case .failure(let err):
                let alert = NSAlert()
                alert.alertStyle = .warning
                alert.messageText = "下载更新包失败"
                alert.informativeText = err.localizedDescription + "\n\n建议：在上方「下载源」切换镜像加速，或手动下载后使用「本地 .zip 离线更新」。"
                alert.addButton(withTitle: "好的")
                alert.runModal()
            case .success(let zipPath):
                self.verifyAndConfirmApply(zipPath: zipPath)
            }
        }
    }

    @objc private func otaPickLocalZip() {
        let panel = NSOpenPanel()
        panel.title = "选择 O1-macOSPack-dijun 更新包 (.zip)"
        panel.allowedContentTypes = [.zip]
        panel.allowsMultipleSelection = false
        panel.canChooseDirectories = false
        guard panel.runModal() == .OK, let url = panel.url else { return }
        otaLogView.string = "▶ 已选择本地更新包：\(url.path)\n▶ 正在执行只读完整性与签名门禁校验…"
        otaProgressBar.doubleValue = 0.25
        otaProgressLabel.stringValue = "正在校验本地更新包 SHA256SUMS.txt 与内核门禁…"
        verifyAndConfirmApply(zipPath: url.path)
    }

    private func verifyAndConfirmApply(zipPath: String) {
        otaManager.verifyLocalPack(zipPath: zipPath) { [weak self] vres in
            guard let self = self else { return }
            switch vres {
            case .failure(let err):
                self.otaProgressBar.doubleValue = 0
                self.otaProgressLabel.stringValue = "更新包校验未通过"
                self.otaLogView.string += "\n❌ 校验未通过：\(err.localizedDescription)"
                let alert = NSAlert()
                alert.alertStyle = .critical
                alert.messageText = "更新包校验失败，已拦截刷写"
                alert.informativeText = err.localizedDescription
                alert.addButton(withTitle: "好的")
                alert.runModal()
            case .success(let info):
                self.otaLogView.string += String(format: "\n✓ 包内校验 100%% 通过：v%@ | os_build=%@ | %d 个文件 | kernel=%.2f MiB (@0x8=%@, @0x8008=%@)",
                                                 info.packVersion, info.packOsBuild, info.verifiedFiles,
                                                 info.kernelSizeMB, info.kernelSub0, info.kernelSub8k)
                if !info.sameOsBuild {
                    self.otaProgressBar.doubleValue = 0
                    self.otaProgressLabel.stringValue = "检测到跨 macOS 大版本更新，需使用 O1 一键部署工具"
                    let alert = NSAlert()
                    alert.alertStyle = .informational
                    alert.messageText = "检测到跨 macOS 大版本升级 (\(info.runningOsBuild) → \(info.packOsBuild))"
                    alert.informativeText = "本机 OTA 仅用于同一 macOS 版本内的驱动 / 内核 / GPU 更新。\n\n为确保系统卷 (SHNGROOT) 与内核版本一致且 100% 保留您的 APFS 用户数据，请使用 Windows / Linux 端「O1 多系统一键部署工具」执行保留数据原地升级。"
                    alert.addButton(withTitle: "好的")
                    alert.runModal()
                    return
                }

                let ovDesc = info.overlayTargets.isEmpty ? "无" : info.overlayTargets.joined(separator: ", ")
                let confirm = NSAlert()
                confirm.alertStyle = .informational
                confirm.messageText = "确认安装适配包 v\(info.packVersion) (\(info.packOsBuild))？"
                confirm.informativeText = """
                • 全量 SHA-256 校验：\(info.verifiedFiles) 个文件 100% 通过
                • 内核门禁：\(String(format: "%.2f", info.kernelSizeMB)) MiB (arm64e @0x8=\(info.kernelSub0), @0x8008=\(info.kernelSub8k))
                • 更新范围：仅更新 ESP 启动载荷与 xnu boot-args（自动保留分区 LBA；APFS 用户数据零触碰）
                • 附带组件 (system_overlay)：\(ovDesc)

                点击「开始写入 ESP」后将请求系统管理员密码，写完自动执行 100% SHA-256 回读复核。
                """
                confirm.addButton(withTitle: "开始写入 ESP")
                confirm.addButton(withTitle: "取消")
                guard confirm.runModal() == .alertFirstButtonReturn else {
                    self.otaProgressLabel.stringValue = "已取消安装"
                    return
                }

                self.otaManager.applyPackElevated(zipPath: zipPath) { [weak self] applyRes in
                    guard let self = self else { return }
                    switch applyRes {
                    case .failure(let err):
                        let alert = NSAlert()
                        alert.alertStyle = .warning
                        alert.messageText = "OTA 更新未完成"
                        alert.informativeText = err.localizedDescription
                        alert.addButton(withTitle: "好的")
                        alert.runModal()
                    case .success:
                        let done = NSAlert()
                        done.alertStyle = .informational
                        done.messageText = "适配包 v\(info.packVersion) 安装成功！"
                        done.informativeText = "所有 ESP 启动载荷已写入并通过 100% SHA-256 磁盘回读核验。\n是否立即重启手机以应用新版本？"
                        done.addButton(withTitle: "立即重启")
                        done.addButton(withTitle: "稍后手动重启")
                        if done.runModal() == .alertFirstButtonReturn {
                            let p = Process()
                            p.executableURL = URL(fileURLWithPath: "/usr/bin/osascript")
                            p.arguments = ["-e", "tell application \"System Events\" to restart"]
                            try? p.run()
                        }
                    }
                }
            }
        }
    }

    @objc private func otaOpenReleasesWeb() {
        if let u = URL(string: otaManager.releasesPageURL) {
            NSWorkspace.shared.open(u)
        }
    }

    private func buildOverviewTab(w: CGFloat, h: CGFloat) -> NSView {
        cardsScroll.frame = NSRect(x: 0, y: 0, width: w, height: h)
        cardsScroll.autoresizingMask = [.width, .height]
        cardsScroll.hasVerticalScroller = true
        cardsScroll.drawsBackground = false
        cardsContainer.frame = NSRect(x: 0, y: 0, width: w - 16, height: h)
        cardsScroll.documentView = cardsContainer
        return cardsScroll
    }

    private func buildTelemetryTab(w: CGFloat, h: CGFloat) -> NSView {
        let v = NSView(frame: NSRect(x: 0, y: 0, width: w, height: h))
        v.autoresizingMask = [.width, .height]
        let gap: CGFloat = 12
        let cw = floor((w - gap * 3) / 2.0)
        let ch: CGFloat = portraitMode ? 180 : 148
        let topY = h - 10 - ch
        let midY = topY - gap - ch

        chartPower.frame = NSRect(x: gap, y: topY, width: cw, height: ch)
        chartPower.titleText = "实时充放电功率 (W)"
        chartPower.strokeColor = .systemGreen

        chartTemp.frame = NSRect(x: gap * 2 + cw, y: topY, width: cw, height: ch)
        chartTemp.titleText = "电池与机身温度 (°C)"
        chartTemp.strokeColor = .systemOrange
        chartTemp.fixedMin = 20; chartTemp.fixedMax = 50

        chartGpu.frame = NSRect(x: gap, y: midY, width: cw, height: ch)
        chartGpu.titleText = "Immortalis-G925 频率 (MHz)"
        chartGpu.strokeColor = .systemBlue
        chartGpu.fixedMin = 0; chartGpu.fixedMax = 1300

        chartMem.frame = NSRect(x: gap * 2 + cw, y: midY, width: cw, height: ch)
        chartMem.titleText = "统一内存占用 (%)"
        chartMem.strokeColor = .systemPurple
        chartMem.fixedMin = 0; chartMem.fixedMax = 100

        v.addSubview(chartPower); v.addSubview(chartTemp)
        v.addSubview(chartGpu); v.addSubview(chartMem)

        let boxH = max(165, midY - 22)
        let box = NSView(frame: NSRect(x: gap, y: 12, width: w - gap * 2, height: boxH))
        box.wantsLayer = true
        box.layer?.cornerRadius = 12
        box.layer?.backgroundColor = NSColor.controlBackgroundColor.withAlphaComponent(0.65).cgColor
        box.layer?.borderWidth = 1
        box.layer?.borderColor = NSColor.separatorColor.withAlphaComponent(0.35).cgColor

        telemetryText.frame = NSRect(x: 12, y: 10, width: box.frame.width - 24, height: boxH - 20)
        telemetryText.font = NSFont.monospacedSystemFont(ofSize: portraitMode ? 11.2 : 12.0, weight: .regular)
        telemetryText.textColor = .labelColor
        box.addSubview(telemetryText)
        v.addSubview(box)
        return v
    }

    private func buildBenchTab(w: CGFloat, h: CGFloat) -> NSView {
        let v = NSView(frame: NSRect(x: 0, y: 0, width: w, height: h))
        v.autoresizingMask = [.width, .height]
        let pad: CGFloat = 12
        let innerW = w - pad * 2
        let canvasH: CGFloat = portraitMode ? 280 : 230
        let canvasY = h - pad - canvasH

        metalCanvas.frame = NSRect(x: pad, y: canvasY, width: innerW, height: canvasH)
        metalCanvas.wantsLayer = true
        metalCanvas.layer?.cornerRadius = 12
        metalCanvas.layer?.masksToBounds = true
        metalCanvas.layer?.borderWidth = 1
        metalCanvas.layer?.borderColor = NSColor.separatorColor.withAlphaComponent(0.4).cgColor
        metalCanvas.onFpsUpdate = { [weak self] fps, avg, p95 in
            self?.benchFpsLabel.stringValue = String(format: "实时 Metal 渲染: %.1f FPS  |  帧耗时 avg %.2f ms  |  P95 %.2f ms", fps, avg, p95)
        }
        v.addSubview(metalCanvas)

        let fpsY = canvasY - 30
        benchFpsLabel.frame = NSRect(x: pad + 2, y: fpsY, width: innerW - 4, height: 22)
        benchFpsLabel.font = NSFont.monospacedDigitSystemFont(ofSize: 13, weight: .semibold)
        v.addSubview(benchFpsLabel)

        metalToggleBtn.target = self
        metalToggleBtn.action = #selector(toggleMetalBench)
        metalToggleBtn.bezelStyle = .rounded

        let blurBtn = NSButton(title: "1440×3200 液态玻璃模糊跑分", target: self, action: #selector(runGpuBlurBench))
        blurBtn.bezelStyle = .rounded

        let cpuBtn = NSButton(title: "X925 单核/10核 CPU 跑分", target: self, action: #selector(runCpuBench))
        cpuBtn.bezelStyle = .rounded

        let awakeBtn = NSButton(title: "切换防休眠", target: self, action: #selector(handleKeepAwake))
        awakeBtn.bezelStyle = .rounded

        let resTopY: CGFloat
        if portraitMode {
            let bw = floor((innerW - 10) / 2.0)
            let row1Y = fpsY - 40
            let row2Y = row1Y - 40
            metalToggleBtn.frame = NSRect(x: pad, y: row1Y, width: bw, height: 32)
            blurBtn.frame = NSRect(x: pad + bw + 10, y: row1Y, width: bw, height: 32)
            cpuBtn.frame = NSRect(x: pad, y: row2Y, width: bw, height: 32)
            awakeBtn.frame = NSRect(x: pad + bw + 10, y: row2Y, width: bw, height: 32)
            resTopY = row2Y - 12
        } else {
            let rowY = fpsY - 42
            metalToggleBtn.frame = NSRect(x: pad, y: rowY, width: 184, height: 34)
            blurBtn.frame = NSRect(x: pad + 194, y: rowY, width: 224, height: 34)
            cpuBtn.frame = NSRect(x: pad + 428, y: rowY, width: 194, height: 34)
            awakeBtn.frame = NSRect(x: pad + 632, y: rowY, width: max(120, innerW - 632), height: 34)
            resTopY = rowY - 14
        }
        v.addSubview(metalToggleBtn); v.addSubview(blurBtn)
        v.addSubview(cpuBtn); v.addSubview(awakeBtn)

        let resH = max(130, resTopY - 14)
        let resBox = NSView(frame: NSRect(x: pad, y: 14, width: innerW, height: resH))
        resBox.wantsLayer = true
        resBox.layer?.cornerRadius = 12
        resBox.layer?.backgroundColor = NSColor.controlBackgroundColor.withAlphaComponent(0.65).cgColor
        resBox.layer?.borderWidth = 1
        resBox.layer?.borderColor = NSColor.separatorColor.withAlphaComponent(0.35).cgColor
        benchResultBox.frame = NSRect(x: 12, y: 10, width: innerW - 24, height: resH - 20)
        benchResultBox.font = NSFont.monospacedSystemFont(ofSize: 12, weight: .regular)
        resBox.addSubview(benchResultBox)
        v.addSubview(resBox)
        return v
    }

    private func buildRawTab(w: CGFloat, h: CGFloat) -> NSView {
        let v = NSView(frame: NSRect(x: 0, y: 0, width: w, height: h))
        v.autoresizingMask = [.width, .height]
        let pad: CGFloat = 12
        let innerW = w - pad * 2

        let topCardH: CGFloat = 112
        let topCard = NSView(frame: NSRect(x: pad, y: h - pad - topCardH, width: innerW, height: topCardH))
        topCard.wantsLayer = true
        topCard.layer?.cornerRadius = 12
        topCard.layer?.backgroundColor = NSColor.controlBackgroundColor.withAlphaComponent(0.65).cgColor
        topCard.layer?.borderWidth = 1
        topCard.layer?.borderColor = NSColor.separatorColor.withAlphaComponent(0.35).cgColor

        rawFpSummary.frame = NSRect(x: 14, y: 42, width: innerW - 28, height: 60)
        rawFpSummary.font = NSFont.monospacedSystemFont(ofSize: 11.5, weight: .medium)
        topCard.addSubview(rawFpSummary)

        let tidBtn = NSButton(title: "打开触控 ID 与密码设置", target: self, action: #selector(openTouchIdSettings))
        tidBtn.bezelStyle = .rounded
        tidBtn.frame = NSRect(x: 14, y: 8, width: 180, height: 28)
        topCard.addSubview(tidBtn)

        let copyBtn = NSButton(title: "复制全部内核遥测", target: self, action: #selector(copyRawTelemetry))
        copyBtn.bezelStyle = .rounded
        copyBtn.frame = NSRect(x: 204, y: 8, width: 150, height: 28)
        topCard.addSubview(copyBtn)

        v.addSubview(topCard)

        rawTelemetryView.isEditable = false
        rawTelemetryView.font = NSFont.monospacedSystemFont(ofSize: 10.8, weight: .regular)
        let scroll = NSScrollView(frame: NSRect(x: pad, y: pad, width: innerW, height: h - pad * 3 - topCardH))
        scroll.documentView = rawTelemetryView
        scroll.hasVerticalScroller = true
        scroll.borderType = .bezelBorder
        v.addSubview(scroll)
        return v
    }

    func selectRawTab() { tabView.selectTabViewItem(withIdentifier: "raw") }

    func update(snapshot s: TelemetrySnapshot, checks: [SubsystemItem]) {
        latestSnap = s
        let pwrStr = String(format: "%+.1fW", s.battWatts)
        bannerSub.stringValue = "macOS 27.3 · \(s.dispPxW)×\(s.dispPxH)@\(Int(round(s.dispHz)))Hz · GPU \(s.gpuMhz)MHz · \(s.battSoc)% (\(pwrStr), \(String(format: "%.1f°C", s.battTempC))) · \(s.uptimeStr)"

        // Responsive 2-column subsystem cards
        let availW = max(540, cardsScroll.contentSize.width)
        let cols = 2
        let gap: CGFloat = 10
        let cardW = floor((availW - gap * 3) / CGFloat(cols))
        let cardH: CGFloat = 80
        let rows = (checks.count + cols - 1) / cols
        let totalH = max(cardsScroll.contentSize.height, CGFloat(rows) * (cardH + gap) + 18)
        cardsContainer.frame = NSRect(x: 0, y: 0, width: availW, height: totalH)

        if cardViews.count != checks.count {
            cardsContainer.subviews.forEach { $0.removeFromSuperview() }
            cardViews.removeAll()
            for idx in 0..<checks.count {
                let col = idx % cols
                let row = idx / cols
                let x = gap + CGFloat(col) * (cardW + gap)
                let y = totalH - 10 - CGFloat(row + 1) * cardH - CGFloat(row) * gap

                let card = NSView(frame: NSRect(x: x, y: y, width: cardW, height: cardH))
                card.wantsLayer = true
                card.layer?.cornerRadius = 12
                card.layer?.backgroundColor = NSColor.controlBackgroundColor.withAlphaComponent(0.7).cgColor
                card.layer?.borderWidth = 1
                card.layer?.borderColor = NSColor.separatorColor.withAlphaComponent(0.32).cgColor

                let ic = NSImageView(frame: NSRect(x: 10, y: 27, width: 22, height: 22))
                let title = NSTextField(labelWithString: "")
                title.frame = NSRect(x: 38, y: 52, width: cardW - 94, height: 18)
                title.font = NSFont.systemFont(ofSize: 12.5, weight: .semibold)
                title.lineBreakMode = .byTruncatingTail

                let badge = NSTextField(labelWithString: "")
                badge.frame = NSRect(x: cardW - 52, y: 52, width: 42, height: 18)
                badge.alignment = .center
                badge.font = NSFont.systemFont(ofSize: 10.8, weight: .bold)
                badge.wantsLayer = true
                badge.layer?.cornerRadius = 6
                badge.layer?.masksToBounds = true

                let sum = NSTextField(labelWithString: "")
                sum.frame = NSRect(x: 38, y: 30, width: cardW - 46, height: 17)
                sum.font = NSFont.monospacedDigitSystemFont(ofSize: 11.3, weight: .medium)
                sum.textColor = .labelColor
                sum.lineBreakMode = .byTruncatingTail

                let det = NSTextField(labelWithString: "")
                det.frame = NSRect(x: 38, y: 10, width: cardW - 46, height: 16)
                det.font = NSFont.monospacedDigitSystemFont(ofSize: 10.3, weight: .regular)
                det.textColor = .secondaryLabelColor
                det.lineBreakMode = .byTruncatingTail

                card.addSubview(ic); card.addSubview(title); card.addSubview(badge); card.addSubview(sum); card.addSubview(det)
                cardsContainer.addSubview(card)
                cardViews.append((ic, title, sum, det, badge, card))
            }
        }

        for (i, item) in checks.enumerated() {
            let (ic, title, sum, det, badge, _) = cardViews[i]
            ic.image = NSImage(systemSymbolName: item.icon, accessibilityDescription: nil)?
                .withSymbolConfiguration(.init(pointSize: 17, weight: .medium))
            ic.contentTintColor = item.level.color
            title.stringValue = item.title
            sum.stringValue = item.summary
            det.stringValue = item.detail
            badge.stringValue = item.level.badge
            badge.textColor = item.level.color
            badge.layer?.backgroundColor = item.level.color.withAlphaComponent(0.16).cgColor
        }

        // Sparklines
        chartPower.push(s.battWatts, label: String(format: "%+.1f W", s.battWatts))
        chartTemp.push(s.battTempC, label: String(format: "%.1f °C", s.battTempC))
        chartGpu.push(Double(s.gpuMhz), label: "\(s.gpuMhz) MHz (T\(s.dvfsTier))")
        chartMem.push(s.memPct, label: String(format: "%.1f / %.1f GB", s.memUsedGB, s.memTotalGB))

        telemetryText.stringValue = """
        SoC 集群频率 : A520 \(s.cpuMhz[0]) | A725L \(s.cpuMhz[1]) | A725H \(s.cpuMhz[2]) | X925 \(s.cpuMhz[3]) MHz (Tier \(s.dvfsTier))
        GPU & 内存   : Immortalis-G925 @ \(s.gpuMhz) MHz | LPDDR5T @ \(s.ddrMbps) MT/s | Drain Cap \(s.maliDrainUs) µs
        显示与硬解   : 单 DSI0 RCH9 TBU 翻帧 \(s.tbuFlips) (故障 \(s.tbuFaults)) | VC9000D 硬解 \(s.vdecOkFrames) 帧 (\(s.vdecHwOn ? "\(s.vdecClkMhz)MHz" : "自动休眠"))
        电池与快充   : \(s.battSoc)% | \(String(format: "%.3f", Double(s.battMv)/1000.0))V | \(s.battMa >= 0 ? "+" : "")\(s.battMa)mA | \(String(format: "%+.2f", s.battWatts))W | \(String(format: "%.1f", s.battTempC))°C | 循环 \(s.battCycles)次 | \(s.cpDiag)
        无线与网络   : 无线充 \(s.wlsOnline ? "充电中" : "待机") (\(s.wlsDiag)) | Wi-Fi IP \(s.wifiIp ?? "未连接") | ↓\(String(format: "%.1f", s.netRxKBps)) ↑\(String(format: "%.1f", s.netTxKBps)) KB/s
        系统负载     : Load \(String(format: "%.2f %.2f %.2f", s.loadAvg.0, s.loadAvg.1, s.loadAvg.2)) | 物理内存 \(String(format: "%.2f / %.2f GB (%.0f%%)", s.memUsedGB, s.memTotalGB, s.memPct))
        """

        let fodStr = s.fpFodMode == 1 ? "录入屏蔽(mode=1)" : (s.fpFodMode == 2 ? "认证屏蔽(mode=2)" : "空闲(mode=0)")
        rawFpSummary.stringValue = """
        Goodix Pacific MP 超声波指纹 : stage=\(s.fpStage)  gf_sess=\(s.fpGfSess)  校准/模板=\(s.fpFsFiles)文件/\(s.fpFsBytes / 1024) KiB
        屏下 FOD 触摸门控状态       : \(fodStr) · 手指按压=\(s.fpFodDown ? "是" : "否") · 按压计数=\(s.fpFodSeq)
        """

        rawTelemetryView.string = """
        === jinghu-perf-diag ===
        \(s.perfDiagRaw)

        === kern.jinghu_fp_status ===
        \(s.fpStatusRaw)

        === kern.jinghu_npu_status ===
        \(s.npuRaw)

        === kern.jinghu_sensors_status ===
        \(s.sensorsRaw)

        === kern.jinghu_cam_status ===
        \(s.camRaw)

        === kern.jinghu_dp_status ===
        \(s.dpRaw)

        === kern.jinghu_vdec_status ===
        \(s.vdecRaw)
        """
    }

    @objc private func handleExport() { onExportReport?() }
    @objc private func handleKeepAwake() { onToggleKeepAwake?() }

    @objc private func openTouchIdSettings() {
        if let u = URL(string: "x-apple.systempreferences:com.apple.Touch-ID-Settings.extension") {
            NSWorkspace.shared.open(u)
        }
    }

    @objc private func copyRawTelemetry() {
        NSPasteboard.general.clearContents()
        NSPasteboard.general.setString(rawTelemetryView.string, forType: .string)
    }

    @objc private func toggleMetalBench() {
        metalRunning.toggle()
        if metalRunning {
            metalToggleBtn.title = "停止 Metal 实测"
            metalCanvas.start()
        } else {
            metalToggleBtn.title = "开始 120Hz Metal 实测"
            metalCanvas.stop()
        }
    }

    @objc private func runGpuBlurBench() {
        benchResultBox.stringValue = "正在运行 1440×3200 全屏 5×5 Liquid Glass 模糊压测 (30 遍)…"
        DispatchQueue.global(qos: .userInitiated).async {
            let msg = Self.executeGpuBlurBench()
            DispatchQueue.main.async { self.benchResultBox.stringValue = msg }
        }
    }

    @objc private func runCpuBench() {
        benchResultBox.stringValue = "正在运行玄戒 O1 X925 单核 + 10核 AMP 多核计算跑分…"
        DispatchQueue.global(qos: .userInitiated).async {
            let t0 = CFAbsoluteTimeGetCurrent()
            var acc: UInt64 = 0
            for i in 1...15_000_000 { acc &+= UInt64(i) &* 2654435761 }
            let singleMs = (CFAbsoluteTimeGetCurrent() - t0) * 1000.0

            let t1 = CFAbsoluteTimeGetCurrent()
            let group = DispatchGroup()
            var partials = [UInt64](repeating: 0, count: 10)
            for core in 0..<10 {
                group.enter()
                DispatchQueue.global(qos: .userInteractive).async {
                    var s: UInt64 = 0
                    for i in 1...15_000_000 { s &+= UInt64(i &+ core) &* 2654435761 }
                    partials[core] = s
                    group.leave()
                }
            }
            group.wait()
            let multiMs = (CFAbsoluteTimeGetCurrent() - t1) * 1000.0
            let speedup = (singleMs * 10.0) / max(1.0, multiMs)
            let checksum = acc ^ partials.reduce(0, ^)
            let res = String(format: """
            ✅ 玄戒 O1 10核 AMP CPU 跑分完成 (校验 0x%llx)
            • X925 单核耗时 : %.1f ms  (Edge 调度优先落 Super 核)
            • 10核并行耗时  : %.1f ms  (等效多核加速比 %.2f×)
            """, checksum, singleMs, multiMs, speedup)
            DispatchQueue.main.async { self.benchResultBox.stringValue = res }
        }
    }

    private static func executeGpuBlurBench() -> String {
        guard let dev = MTLCreateSystemDefaultDevice(), let q = dev.makeCommandQueue() else {
            return "❌ 无法创建 Metal 设备"
        }
        let src = """
        #include <metal_stdlib>
        using namespace metal;
        struct VOut { float4 pos [[position]]; float2 uv; };
        vertex VOut vmain(uint vid [[vertex_id]]) {
            float2 p[3] = { float2(-1,-1), float2(3,-1), float2(-1,3) };
            VOut o; o.pos = float4(p[vid], 0, 1); o.uv = p[vid]*0.5 + 0.5; return o;
        }
        fragment half4 fblur(VOut in [[stage_in]], texture2d<half> tex [[texture(0)]], sampler s [[sampler(0)]]) {
            float2 ts = 1.0 / float2(tex.get_width(), tex.get_height());
            half4 acc = half4(0);
            for (int dy = -2; dy <= 2; ++dy)
                for (int dx = -2; dx <= 2; ++dx)
                    acc += tex.sample(s, in.uv + float2(dx, dy) * ts * 2.0);
            return acc * half(1.0 / 25.0);
        }
        """
        guard let lib = try? dev.makeLibrary(source: src, options: nil) else { return "❌ Metal 着色器编译失败" }
        let pd = MTLRenderPipelineDescriptor()
        pd.vertexFunction = lib.makeFunction(name: "vmain")
        pd.fragmentFunction = lib.makeFunction(name: "fblur")
        pd.colorAttachments[0].pixelFormat = .bgra8Unorm
        guard let pso = try? dev.makeRenderPipelineState(descriptor: pd) else { return "❌ PSO 创建失败" }
        let sd = MTLSamplerDescriptor(); sd.minFilter = .linear; sd.magFilter = .linear
        let samp = dev.makeSamplerState(descriptor: sd)!
        let td = MTLTextureDescriptor.texture2DDescriptor(pixelFormat: .bgra8Unorm, width: 1440, height: 3200, mipmapped: false)
        td.storageMode = .private; td.usage = [.shaderRead, .renderTarget]
        guard let texA = dev.makeTexture(descriptor: td), let texB = dev.makeTexture(descriptor: td) else {
            return "❌ 分配 1440×3200 纹理失败"
        }
        for _ in 0..<3 {
            let cb = q.makeCommandBuffer()!
            let rpd = MTLRenderPassDescriptor()
            rpd.colorAttachments[0].texture = texB; rpd.colorAttachments[0].loadAction = .dontCare; rpd.colorAttachments[0].storeAction = .store
            let enc = cb.makeRenderCommandEncoder(descriptor: rpd)!
            enc.setRenderPipelineState(pso); enc.setFragmentTexture(texA, index: 0); enc.setFragmentSamplerState(samp, index: 0)
            enc.drawPrimitives(type: .triangle, vertexStart: 0, vertexCount: 3); enc.endEncoding()
            cb.commit(); cb.waitUntilCompleted()
        }
        let n = 30
        let t0 = CFAbsoluteTimeGetCurrent()
        var prev: MTLCommandBuffer?
        for i in 0..<n {
            let cb = q.makeCommandBuffer()!
            let rpd = MTLRenderPassDescriptor()
            rpd.colorAttachments[0].texture = (i % 2 == 0) ? texB : texA
            rpd.colorAttachments[0].loadAction = .dontCare; rpd.colorAttachments[0].storeAction = .store
            let enc = cb.makeRenderCommandEncoder(descriptor: rpd)!
            enc.setRenderPipelineState(pso)
            enc.setFragmentTexture((i % 2 == 0) ? texA : texB, index: 0)
            enc.setFragmentSamplerState(samp, index: 0)
            enc.drawPrimitives(type: .triangle, vertexStart: 0, vertexCount: 3)
            enc.endEncoding()
            cb.commit()
            prev?.waitUntilCompleted()
            prev = cb
        }
        prev?.waitUntilCompleted()
        let dt = (CFAbsoluteTimeGetCurrent() - t0) * 1000.0
        let avg = dt / Double(n)
        let fps = 1000.0 / max(0.01, avg)
        return String(format: """
        ✅ Immortalis-G925 MC16 全屏 1440×3200 25-tap 液态玻璃模糊跑分完成
        • 设备名称 : %@ (显存工作集 %d MB)
        • 30 遍总耗时 : %.1f ms  |  单遍平均 : %.2f ms  |  等效吞吐 : %.1f FPS
        """, dev.name, Int(dev.recommendedMaxWorkingSetSize / (1024*1024)), dt, avg, fps)
    }

    func windowWillClose(_ notification: Notification) {
        if metalRunning {
            metalRunning = false
            metalToggleBtn.title = "开始 120Hz Metal 实测"
            metalCanvas.stop()
        }
    }
}

// MARK: - App Delegate & Menu Bar Controller

private final class DijunStatusApp: NSObject, NSApplicationDelegate {
    private let collector = TelemetryCollector()
    private var statusItem: NSStatusItem!
    private var menu = NSMenu()
    private var menuSummaryItem = NSMenuItem(title: "正在加载…", action: nil, keyEquivalent: "")
    private var menuSocItem = NSMenuItem(title: "", action: nil, keyEquivalent: "")
    private var menuVdecItem = NSMenuItem(title: "", action: nil, keyEquivalent: "")
    private var menuFpItem = NSMenuItem(title: "超声波指纹：读取中…", action: #selector(showRawDashboard), keyEquivalent: "f")
    private var menuKeepAwakeItem: NSMenuItem!
    private var dashboard: DashboardWindowController?
    private var timer: Timer?
    private var sleepAssertionId: IOPMAssertionID = 0
    private var keepAwake = false
    private var latestSnap = TelemetrySnapshot()
    private var currentPollInterval: TimeInterval = 5.0

    func applicationDidFinishLaunching(_ notification: Notification) {
        NSApp.setActivationPolicy(.accessory)
        setupMenuBar()
        let openDashboard = !CommandLine.arguments.contains("--menubar-only")
        if openDashboard {
            showDashboard()
        }
        refreshNow()
        rescheduleTimer(interval: openDashboard ? 2.0 : 5.0)
    }

    private func rescheduleTimer(interval: TimeInterval) {
        if timer != nil && abs(currentPollInterval - interval) < 0.1 { return }
        currentPollInterval = interval
        timer?.invalidate()
        timer = Timer.scheduledTimer(withTimeInterval: interval, repeats: true) { [weak self] _ in
            self?.refreshNow()
        }
        timer?.tolerance = interval * 0.30
    }

    func applicationShouldHandleReopen(_ sender: NSApplication, hasVisibleWindows flag: Bool) -> Bool {
        if !flag { showDashboard() }
        return true
    }

    private func setupMenuBar() {
        statusItem = NSStatusBar.system.statusItem(withLength: NSStatusItem.variableLength)
        statusItem.button?.font = NSFont.monospacedDigitSystemFont(ofSize: 12, weight: .medium)
        statusItem.button?.title = "O1 · --%"

        let openItem = NSMenuItem(title: "打开 15S Pro 硬件监测面板", action: #selector(showDashboard), keyEquivalent: "d")
        openItem.target = self
        menu.addItem(openItem)

        let updateItem = NSMenuItem(title: "检查系统更新 (OTA)…", action: #selector(showUpdateDashboard), keyEquivalent: "u")
        updateItem.target = self
        menu.addItem(updateItem)
        menu.addItem(.separator())

        menuSummaryItem.isEnabled = false
        menuSocItem.isEnabled = false
        menuVdecItem.isEnabled = false
        menuFpItem.target = self
        menu.addItem(menuSummaryItem)
        menu.addItem(menuSocItem)
        menu.addItem(menuVdecItem)
        menu.addItem(menuFpItem)
        menu.addItem(.separator())

        menuKeepAwakeItem = NSMenuItem(title: "保持屏幕常亮 (防休眠)", action: #selector(toggleKeepAwake), keyEquivalent: "k")
        menuKeepAwakeItem.target = self
        menu.addItem(menuKeepAwakeItem)

        let exportItem = NSMenuItem(title: "导出完整硬件诊断报告到桌面", action: #selector(exportReport), keyEquivalent: "e")
        exportItem.target = self
        menu.addItem(exportItem)
        menu.addItem(.separator())

        let quitItem = NSMenuItem(title: "退出 DijunStatus", action: #selector(quitApp), keyEquivalent: "q")
        quitItem.target = self
        menu.addItem(quitItem)

        statusItem.menu = menu
    }

    @objc private func showRawDashboard() {
        showDashboard()
        dashboard?.selectRawTab()
    }

    @objc private func showUpdateDashboard() {
        showDashboard()
        dashboard?.selectUpdateTab(autoCheck: true)
    }

    @objc private func showDashboard() {
        if dashboard == nil {
            let d = DashboardWindowController()
            d.onExportReport = { [weak self] in self?.exportReport() }
            d.onToggleKeepAwake = { [weak self] in self?.toggleKeepAwake() }
            dashboard = d
        }
        NSApp.activate(ignoringOtherApps: true)
        dashboard?.showWindow(nil)
        dashboard?.window?.makeKeyAndOrderFront(nil)
        rescheduleTimer(interval: 2.0)
        let checks = collector.buildSubsystemChecks(latestSnap)
        dashboard?.update(snapshot: latestSnap, checks: checks)
    }

    @objc private func toggleKeepAwake() {
        if keepAwake {
            if sleepAssertionId != 0 {
                IOPMAssertionRelease(sleepAssertionId)
                sleepAssertionId = 0
            }
            keepAwake = false
        } else {
            let rc = IOPMAssertionCreateWithName(
                kIOPMAssertionTypePreventUserIdleDisplaySleep as CFString,
                IOPMAssertionLevel(kIOPMAssertionLevelOn),
                "DijunStatus Keep Awake" as CFString,
                &sleepAssertionId
            )
            keepAwake = (rc == kIOReturnSuccess)
        }
        menuKeepAwakeItem.state = keepAwake ? .on : .off
    }

    @objc private func exportReport() {
        let s = latestSnap
        let checks = collector.buildSubsystemChecks(s)
        let df = DateFormatter(); df.dateFormat = "yyyyMMdd_HHmmss"
        let fname = "DijunDiag_\(df.string(from: Date())).txt"
        let path = (NSHomeDirectory() as NSString).appendingPathComponent("Desktop/\(fname)")
        var lines: [String] = []
        lines.append("=== Xiaomi 15S Pro (dijun / O2S / XRING O1 / 16 GiB) macOS 27.3 硬件诊断报告 ===")
        lines.append("生成时间: \(Date())  |  已运行: \(s.uptimeStr)")
        lines.append("屏幕: \(s.dispPxW)x\(s.dispPxH) (逻辑 \(s.dispLogW)x\(s.dispLogH)) @ \(String(format: "%.2f", s.dispHz)) Hz")
        lines.append("DVFS Tier \(s.dvfsTier): CPU=\(s.cpuMhz) MHz  GPU=\(s.gpuMhz) MHz  DDR=\(s.ddrMbps) MT/s")
        lines.append(String(format: "电池: %d%%  %.3fV  %+dmA  %+.2fW  %.1f°C  cycles=%d  charging=%@", s.battSoc, Double(s.battMv)/1000.0, s.battMa, s.battWatts, s.battTempC, s.battCycles, s.battCharging ? "YES" : "NO"))
        lines.append("无线充: online=\(s.wlsOnline ? 1 : 0) diag=\(s.wlsDiag)")
        lines.append("")
        lines.append("--- 14 项硬件自检 ---")
        for c in checks {
            lines.append("[\(c.level.badge)] \(c.title): \(c.summary) | \(c.detail)")
        }
        lines.append("")
        lines.append("--- 原始内核遥测 ---")
        lines.append("jinghu-perf-diag: \(s.perfDiagRaw)")
        lines.append("kern.jinghu_fp_status: \(s.fpStatusRaw)")
        lines.append("kern.jinghu_vdec_status: \(s.vdecRaw)")
        lines.append("kern.jinghu_dp_status: \(s.dpRaw)")
        lines.append("kern.jinghu_npu_status: \(s.npuRaw)")
        lines.append("kern.jinghu_sensors_status: \(s.sensorsRaw)")
        lines.append("kern.jinghu_cam_status: \(s.camRaw)")
        let content = lines.joined(separator: "\n") + "\n"
        try? content.write(toFile: path, atomically: true, encoding: .utf8)

        let alert = NSAlert()
        alert.messageText = "诊断报告已导出"
        alert.informativeText = "已保存至：\(path)"
        alert.addButton(withTitle: "好的")
        alert.runModal()
    }

    @objc private func quitApp() {
        if sleepAssertionId != 0 { IOPMAssertionRelease(sleepAssertionId) }
        NSApp.terminate(nil)
    }

    private func refreshNow() {
        let dashVisible = (dashboard?.window?.isVisible == true)
        rescheduleTimer(interval: dashVisible ? 2.0 : 5.0)

        let snap = collector.collect()
        latestSnap = snap

        let pwr = String(format: "%+.0fW", snap.battWatts)
        let awakeTag = keepAwake ? " ☀" : ""
        statusItem.button?.title = String(format: "O1 %d%% %@ %.1f°C%@", snap.battSoc, pwr, snap.battTempC, awakeTag)

        menuSummaryItem.title = String(format: "电池 %d%% · %.2fV · %+dmA (%.1f°C)", snap.battSoc, Double(snap.battMv)/1000.0, snap.battMa, snap.battTempC)
        menuSocItem.title = "Tier \(snap.dvfsTier) · X925 \(snap.cpuMhz[3])MHz · GPU \(snap.gpuMhz)MHz · DDR \(snap.ddrMbps)"
        menuVdecItem.title = "4K硬解 \(snap.vdecOkFrames)帧 (\(snap.vdecHwOn ? "\(snap.vdecClkMhz)MHz" : "已自动休眠")) · TBU \(snap.tbuFlips)帧"
        menuFpItem.title = "超声波指纹：\(snap.fpFsBytes >= 200_000 ? "已校准就绪" : "待校准") · FOD mode=\(snap.fpFodMode)"

        if dashVisible, let d = dashboard {
            let checks = collector.buildSubsystemChecks(snap)
            d.update(snapshot: snap, checks: checks)
        }
    }
}

private let app = NSApplication.shared
private let delegate = DijunStatusApp()
app.delegate = delegate
app.run()
