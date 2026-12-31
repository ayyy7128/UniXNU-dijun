// SPDX-License-Identifier: BSD-2-Clause-Patent
// Root fingerprint management helper & daemon for Xiaomi Pad 7 Ultra (jinghu).
import Foundation
import Darwin
import IOKit

let fm = FileManager.default
let db = URL(fileURLWithPath: "/var/db/jinghu-fp")
let helperDir = "/Library/PrivilegedHelperTools/org.unixnu.jinghu-fingerprint"
let cliPath = "\(helperDir)/jinghu-fp-cli"
let policyToolPath = "\(helperDir)/jinghu-fp-login-policy"

func fail(_ text: String) -> Never {
    FileHandle.standardError.write(Data((text + "\n").utf8))
    exit(1)
}

func secure(_ path: String) throws {
    let a = try fm.attributesOfItem(atPath: path)
    guard a[.type] as? FileAttributeType == .typeRegular,
          (a[.ownerAccountID] as? NSNumber)?.intValue == 0,
          ((a[.posixPermissions] as? NSNumber)?.intValue ?? 0) & 0o022 == 0 else {
        fail("Unsafe installed file: \(path)")
    }
}

func save(_ url: URL, _ data: Data, _ mode: Int = 0o600) throws {
    try data.write(to: url, options: .atomic)
    try fm.setAttributes([.posixPermissions: mode], ofItemAtPath: url.path)
}

func json(_ value: Any) throws -> Data {
    try JSONSerialization.data(withJSONObject: value, options: [.sortedKeys])
}

func runTool(_ path: String, _ arguments: [String]) throws -> (Int32, String) {
    try secure(path)
    let p = Process(), pipe = Pipe()
    p.executableURL = URL(fileURLWithPath: path)
    p.arguments = arguments
    p.standardOutput = pipe
    p.standardError = pipe
    try p.run()
    let data = pipe.fileHandleForReading.readDataToEndOfFile()
    p.waitUntilExit()
    return (p.terminationStatus, String(decoding: data, as: UTF8.self))
}

func isConsoleLocked() -> Bool {
    let root = IORegistryGetRootEntry(kIOMainPortDefault)
    guard root != 0 else { return false }
    defer { IOObjectRelease(root) }
    guard let prop = IORegistryEntryCreateCFProperty(root, "IOConsoleLocked" as CFString, kCFAllocatorDefault, 0)?.takeRetainedValue() else {
        return false
    }
    return (prop as? Bool) == true
}

func monotonicMs() -> UInt64 {
    var ts = timespec()
    clock_gettime(CLOCK_MONOTONIC, &ts)
    return UInt64(ts.tv_sec) * 1000 + UInt64(ts.tv_nsec / 1_000_000)
}

func triggerKernelFpUnlockSubmit() {
    var cmd: Int32 = 30
    _ = sysctlbyname("kern.jinghu_fp_ctrl", nil, nil, &cmd, MemoryLayout<Int32>.size)
}

private let bootPwStampPath = "/var/run/jinghu-fp-boot-pw-unlocked"

private func currentBootUUID() -> String {
    var size: Int = 0
    guard sysctlbyname("kern.bootsessionuuid", nil, &size, nil, 0) == 0, size > 0 else { return "" }
    var buf = [CChar](repeating: 0, count: size + 1)
    guard sysctlbyname("kern.bootsessionuuid", &buf, &size, nil, 0) == 0 else { return "" }
    return String(cString: buf).trimmingCharacters(in: .whitespacesAndNewlines)
}

private func mkbUnlockedSinceBoot() -> Bool {
    guard let h = dlopen("/System/Library/PrivateFrameworks/MobileKeyBag.framework/MobileKeyBag", RTLD_LAZY),
          let sym = dlsym(h, "MKBDeviceUnlockedSinceBoot") else {
        return false
    }
    typealias Fn = @convention(c) () -> Int32
    return unsafeBitCast(sym, to: Fn.self)() == 1
}

private func mkbDeviceUnlockedNow() -> Bool {
    guard let h = dlopen("/System/Library/PrivateFrameworks/MobileKeyBag.framework/MobileKeyBag", RTLD_LAZY),
          let sym = dlsym(h, "MKBGetDeviceLockState") else {
        return true
    }
    typealias Fn = @convention(c) (UnsafeRawPointer?) -> Int32
    return unsafeBitCast(sym, to: Fn.self)(nil) == 0
}

private func hasBootPasswordUnlockStamp() -> Bool {
    let cur = currentBootUUID()
    guard !cur.isEmpty,
          let saved = try? String(contentsOfFile: bootPwStampPath, encoding: .utf8)
              .trimmingCharacters(in: .whitespacesAndNewlines) else {
        return false
    }
    return saved == cur
}

private func markBootPasswordUnlocked() {
    let cur = currentBootUUID()
    guard !cur.isEmpty else { return }
    let tmp = "\(bootPwStampPath).tmp.\(getpid())"
    unlink(tmp)
    let fd = open(tmp, O_CREAT | O_EXCL | O_WRONLY | O_NOFOLLOW | O_CLOEXEC, 0o600)
    if fd >= 0 {
        let line = cur + "\n"
        _ = line.withCString { Darwin.write(fd, $0, strlen($0)) }
        close(fd)
        rename(tmp, bootPwStampPath)
    }
}

private let hudWriteLock = NSLock()
private var lastHudKey = ""

func writeHudState(state: String, detail: String = "", attempt: Int = 0, force: Bool = false) {
    let key = "\(state)|\(detail)|\(attempt)"
    hudWriteLock.lock()
    if !force && key == lastHudKey {
        hudWriteLock.unlock()
        return
    }
    lastHudKey = key
    hudWriteLock.unlock()

    let hudPath = "/var/run/jinghu-fp-hud-state"
    let obj: [String: Any] = [
        "state": state,
        "detail": detail,
        "attempt": attempt,
        "ts": monotonicMs()
    ]
    guard let data = try? JSONSerialization.data(withJSONObject: obj, options: [.sortedKeys]) else { return }
    let tmp = "\(hudPath).tmp.\(getpid())"
    unlink(tmp)
    let fd = open(tmp, O_CREAT | O_EXCL | O_WRONLY | O_NOFOLLOW | O_CLOEXEC, 0o644)
    if fd >= 0 {
        data.withUnsafeBytes { raw in
            if let base = raw.baseAddress {
                _ = Darwin.write(fd, base, raw.count)
            }
        }
        close(fd)
        rename(tmp, hudPath)
    }
}

func startLockscreenWatcher() {
    let ticketPath = "/var/run/jinghu-fp-unlock-ticket"
    let enabledPath = "/var/db/jinghu-fp/screensaver_enabled"
    let disabledPath = "/var/db/jinghu-fp/lockscreen_disabled"
    let reefsPath = "/var/db/jinghu-fp/reefs.bin"
    let ownerPath = "/var/db/jinghu-fp/owner_uid"

    DispatchQueue.global(qos: .userInitiated).async {
        var hudShown = false
        var sawLockedScreen = false
        var unlockedByFp = false
        var unlockDwellStartMs: UInt64 = 0
        var cachedOwnerUid: UInt32 = 0
        var cachedOwnerName = ""
        // If daemon restarted mid-session well after boot while desktop is already unlocked
        // and Keybag is unlocked since boot, preserve biometric availability.
        if !isConsoleLocked() && mkbUnlockedSinceBoot() && ProcessInfo.processInfo.systemUptime > 90.0 {
            var conSt = stat()
            if stat("/dev/console", &conSt) == 0 && conSt.st_uid >= 500 {
                markBootPasswordUnlocked()
            }
        }
        while true {
            let lockedNow = isConsoleLocked()
            if !lockedNow {
                if hudShown {
                    hudShown = false
                    writeHudState(state: "hidden")
                }
                // Auto-login leaves IOConsoleLocked=false during boot until loginwindow engages
                // boot screen lock (kAutoLoginUserScreenLockedKey). NEVER stamp before we have
                // actually observed a locked screen (sawLockedScreen == true)!
                // Once the user unlocks from that locked screen with their password (!unlockedByFp)
                // and both IOConsoleLocked==false and MKBGetDeviceLockState==0 hold for >= 2.0s,
                // stamp boot password unlock permanently for this boot session.
                if sawLockedScreen && !unlockedByFp && !hasBootPasswordUnlockStamp() {
                    if unlockDwellStartMs == 0 {
                        unlockDwellStartMs = monotonicMs()
                    } else if monotonicMs() &- unlockDwellStartMs >= 2000 {
                        var conSt = stat()
                        if stat("/dev/console", &conSt) == 0 && conSt.st_uid >= 500 &&
                           mkbUnlockedSinceBoot() && mkbDeviceUnlockedNow() {
                            markBootPasswordUnlocked()
                            sawLockedScreen = false
                            unlockDwellStartMs = 0
                        }
                    }
                } else {
                    unlockDwellStartMs = 0
                }
                Thread.sleep(forTimeInterval: unlockDwellStartMs == 0 ? 0.50 : 0.25)
                continue
            }

            // Screen is currently locked: reset unlock dwell timer and clear prior-session FP flag
            unlockDwellStartMs = 0
            unlockedByFp = false

            guard fm.fileExists(atPath: enabledPath),
                  !fm.fileExists(atPath: disabledPath),
                  let ownerStr = try? String(contentsOfFile: ownerPath, encoding: .utf8).trimmingCharacters(in: .whitespacesAndNewlines),
                  let ownerUid = UInt32(ownerStr), ownerUid >= 500,
                  let reefsAttr = try? fm.attributesOfItem(atPath: reefsPath),
                  let reefsSize = (reefsAttr[.size] as? NSNumber)?.int64Value, reefsSize >= 450000 else {
                if hudShown {
                    hudShown = false
                    writeHudState(state: "hidden")
                }
                Thread.sleep(forTimeInterval: 0.25)
                continue
            }

            if cachedOwnerUid != ownerUid || cachedOwnerName.isEmpty {
                cachedOwnerUid = ownerUid
                if let pw = getpwuid(ownerUid), let cName = pw.pointee.pw_name {
                    cachedOwnerName = String(cString: cName)
                }
            }

            var conSt = stat()
            guard stat("/dev/console", &conSt) == 0, conSt.st_uid == ownerUid else {
                if hudShown {
                    hudShown = false
                    writeHudState(state: "hidden")
                }
                Thread.sleep(forTimeInterval: 0.5)
                continue
            }

            sawLockedScreen = true

            // Enforce Mac Touch ID first-boot policy: biometric unlock is strictly disabled
            // until the user unlocks with their login password once after boot.
            if !mkbUnlockedSinceBoot() || !hasBootPasswordUnlockStamp() {
                hudShown = true
                writeHudState(state: "bfu", detail: "重启后请先输入密码以启用指纹")
                Thread.sleep(forTimeInterval: 0.50)
                continue
            }

            hudShown = true
            writeHudState(state: "ready", detail: "指纹已就绪 · 轻触电源键解锁")

            let proc = Process(), pipe = Pipe()
            proc.executableURL = URL(fileURLWithPath: cliPath)
            proc.arguments = ["identify", "60000"]
            proc.standardOutput = pipe
            proc.standardError = pipe
            do {
                try proc.run()
            } catch {
                Thread.sleep(forTimeInterval: 1.0)
                continue
            }

            var allText = ""
            var pending = ""
            let readQueue = DispatchQueue(label: "org.unixnu.jinghu-fp.reader")
            let textLock = NSLock()
            let readGroup = DispatchGroup()
            readGroup.enter()
            readQueue.async {
                defer { readGroup.leave() }
                while true {
                    let chunk = pipe.fileHandleForReading.availableData
                    if chunk.isEmpty { break }
                    let str = String(decoding: chunk, as: UTF8.self)
                    textLock.lock()
                    allText += str
                    textLock.unlock()
                    pending += str
                    while let nl = pending.firstIndex(of: "\n") {
                        let line = String(pending[..<nl]).trimmingCharacters(in: .whitespacesAndNewlines)
                        pending = String(pending[pending.index(after: nl)...])
                        if line == "FINGER_DOWN" {
                            writeHudState(state: "scanning", detail: "正在验证指纹…")
                        } else if line.hasPrefix("MATCH fid=") {
                            writeHudState(state: "matched", detail: "指纹已验证 · 正在解锁")
                        } else if line.hasPrefix("NO_MATCH") {
                            var att = 1
                            if let r = line.range(of: "attempt="),
                               let v = Int(line[r.upperBound...].prefix(while: { $0.isNumber })) {
                                att = v
                            }
                            if att >= 5 {
                                writeHudState(state: "lockout", detail: "指纹尝试过多，请稍候或输入密码", attempt: att, force: true)
                            } else {
                                writeHudState(state: "failed", detail: "未能识别指纹，请再试一次 (\(att)/5)", attempt: att, force: true)
                            }
                        }
                    }
                }
            }

            while proc.isRunning {
                if !isConsoleLocked() || !fm.fileExists(atPath: enabledPath) || fm.fileExists(atPath: disabledPath) {
                    kill(proc.processIdentifier, SIGTERM)
                    break
                }
                Thread.sleep(forTimeInterval: 0.1)
            }
            proc.waitUntilExit()
            readGroup.wait()

            textLock.lock()
            let text = allText
            textLock.unlock()

            if proc.terminationStatus == 0 && isConsoleLocked() {
                unlockedByFp = true
                writeHudState(state: "matched", detail: "指纹已验证 · 正在解锁")
                var matchedFid: UInt32 = 1
                if let re = try? NSRegularExpression(pattern: "MATCH fid=([0-9]+)"),
                   let m = re.firstMatch(in: text, range: NSRange(text.startIndex..., in: text)),
                   let r = Range(m.range(at: 1), in: text),
                   let v = UInt32(text[r]), v > 0 {
                    matchedFid = v
                }

                // Write single-use 0600 root ticket atomically (includes cached username so auth plugin avoids slow getpwnam)
                let payload = cachedOwnerName.isEmpty
                    ? "\(monotonicMs()) \(ownerUid) \(matchedFid)\n"
                    : "\(monotonicMs()) \(ownerUid) \(matchedFid) \(cachedOwnerName)\n"
                let tmpPath = "\(ticketPath).tmp.\(getpid())"
                unlink(tmpPath)
                let fd = open(tmpPath, O_CREAT | O_EXCL | O_WRONLY | O_NOFOLLOW | O_CLOEXEC, 0o600)
                if fd >= 0 {
                    _ = payload.withCString { Darwin.write(fd, $0, strlen($0)) }
                    close(fd)
                    rename(tmpPath, ticketPath)

                    // Trigger kernel NativeHidInput wake + Space + Return.
                    // Wait patiently in 50ms polls so we NEVER double-submit Space+Return while authd is spawning
                    // authorizationhost, and NEVER unlink the ticket prematurely before JinghuFingerprint:unlock reads it!
                    let waitStepsPerAttempt = [36, 64] // 1.8s after attempt 0, 3.2s after attempt 1 (5.0s total grace)
                    for (attempt, steps) in waitStepsPerAttempt.enumerated() {
                        if !fm.fileExists(atPath: ticketPath) || !isConsoleLocked() { break }
                        triggerKernelFpUnlockSubmit()
                        for _ in 0..<steps {
                            Thread.sleep(forTimeInterval: 0.05)
                            if !fm.fileExists(atPath: ticketPath) || !isConsoleLocked() { break }
                        }
                        if attempt == 0 && (!fm.fileExists(atPath: ticketPath) || !isConsoleLocked()) {
                            break
                        }
                    }
                    // Clean up ticket only if still unconsumed after full grace window
                    if fm.fileExists(atPath: ticketPath) {
                        unlink(ticketPath)
                    }
                }
                // Wait until lockscreen closes (up to 1.5s) so we don't immediately re-arm while unlocking
                for _ in 0..<30 {
                    if !isConsoleLocked() { break }
                    Thread.sleep(forTimeInterval: 0.05)
                }
                if !isConsoleLocked() {
                    hudShown = false
                    writeHudState(state: "hidden")
                }
            } else {
                if text.contains("attempt=5") {
                    Thread.sleep(forTimeInterval: 2.0)
                } else {
                    Thread.sleep(forTimeInterval: 0.15)
                }
            }
        }
    }
}

if CommandLine.arguments == [CommandLine.arguments[0], "--daemon"] {
    startLockscreenWatcher()
    do { try fpServe() } catch { fail(error.localizedDescription) }
}

var args = Array(CommandLine.arguments.dropFirst())
guard geteuid() == 0, args.count >= 5 else { fail("Administrator authorization required") }
let action = args.removeFirst()

func value(_ key: String) -> String? {
    guard let i = args.firstIndex(of: key), i + 1 < args.count else { return nil }
    return args[i + 1]
}

guard let uidText = value("--uid"), let uid = UInt32(uidText),
      let request = value("--request"), UUID(uuidString: request) != nil else {
    fail("Invalid request")
}

let validActions = [
    "list", "enroll", "verify", "delete", "rename",
    "enable", "disable", "enable-lockscreen", "disable-lockscreen"
]
guard validActions.contains(action) else { fail("Invalid action") }

do {
    try secure(db.appendingPathComponent("owner_uid").path)
    let owner = try String(contentsOf: db.appendingPathComponent("owner_uid"), encoding: .utf8)
        .trimmingCharacters(in: .whitespacesAndNewlines)
    guard owner == uidText, uid > 0 else {
        fail("此指纹数据库属于其他账户")
    }

    var operationLock: Int32 = -1
    if action != "disable" && action != "disable-lockscreen" {
        operationLock = open("/var/run/jinghu-fp-manager.lock", O_CREAT | O_RDWR | O_NOFOLLOW | O_CLOEXEC, 0o600)
        var metadata = stat()
        guard operationLock >= 0, fstat(operationLock, &metadata) == 0,
              metadata.st_uid == 0, metadata.st_mode & 0o022 == 0,
              metadata.st_mode & S_IFMT == S_IFREG, metadata.st_nlink == 1,
              flock(operationLock, LOCK_EX | LOCK_NB) == 0 else {
            fail("指纹服务忙，请稍后再试")
        }
    }
    defer { if operationLock >= 0 { close(operationLock) } }

    let progressURL = URL(fileURLWithPath: "/var/run/jinghu-fp-ui-\(uid).json")
    func update(_ text: String, _ amount: Double = 0) throws {
        try save(progressURL, json([
            "request": request,
            "text": text,
            "progress": amount,
            "updated": ProcessInfo.processInfo.systemUptime
        ]), 0o644)
    }

    func runCli(_ arguments: [String]) throws -> String {
        try secure(cliPath)
        if arguments.first == "enroll" {
            try update("请轻触并抬起侧边指纹键，逐步变换按压角度 (0/26)", 0.02)
        } else if arguments.first == "identify" {
            try update("请轻触侧边指纹键进行识别测试（10 秒内）…", 0.3)
        } else {
            try update("正在与 TrustZone 指纹传感器通信…", 0.2)
        }

        let process = Process(), pipe = Pipe()
        process.executableURL = URL(fileURLWithPath: cliPath)
        process.arguments = arguments
        process.standardOutput = pipe
        process.standardError = pipe
        try process.run()

        var all = "", pending = "", amount: Double = 0.02
        while true {
            let data = pipe.fileHandleForReading.availableData
            if data.isEmpty { break }
            let text = String(decoding: data, as: UTF8.self)
            all += text
            pending += text
            if all.utf8.count > 65536 { all = String(all.suffix(32768)) }
            while let end = pending.firstIndex(of: "\n") {
                let line = String(pending[..<end])
                pending = String(pending[pending.index(after: end)...])
                if line.contains("activity=down") {
                    try update("检测到手指按压，正在采样…", amount)
                } else if line.contains("activity=lift") {
                    try update("请再次轻触并微调手指角度", amount)
                } else if line.contains("duplicate") {
                    try update("按压区域重复，请稍微移动手指位置后重试", amount)
                } else if let range = line.range(of: "remaining="),
                          let rem = Int(line[range.upperBound...].prefix(while: { $0.isNumber })) {
                    let done = max(0, min(26, 26 - rem))
                    amount = max(0.04, min(1.0, Double(done) / 26.0))
                    if rem == 0 {
                        try update("采样完成 (26/26)，正在加密保存到 TrustZone…", 0.98)
                    } else {
                        try update("已采集 \(done)/26 次，请抬起手指换角度再按", amount)
                    }
                }
            }
        }
        process.waitUntilExit()
        guard process.terminationStatus == 0 else {
            let errors = all.split(separator: "\n").filter {
                let s = $0.lowercased()
                return ["failed", "error", "timeout", "cancelled", "missing", "busy"].contains(where: { s.contains($0) })
            }
            let detail = errors.suffix(3).joined(separator: "\n")
            if arguments.first == "identify" {
                fail("未识别到已录入指纹或等待超时")
            }
            fail(detail.isEmpty ? "指纹操作失败或超时" : detail)
        }
        return all
    }

    let namesURL = db.appendingPathComponent("names.json")
    var names = [String: String]()
    if fm.fileExists(atPath: namesURL.path) {
        try secure(namesURL.path)
        names = (try JSONSerialization.jsonObject(with: Data(contentsOf: namesURL))) as? [String: String] ?? [:]
    }

    let sudoDisabledURL = db.appendingPathComponent("sudo_disabled")
    let screensaverEnabledURL = db.appendingPathComponent("screensaver_enabled")

    if action == "disable" {
        try save(sudoDisabledURL, Data("disabled\n".utf8))
        try update("已关闭 sudo 指纹认证", 1)
        FileHandle.standardOutput.write(try json([
            "enabled": false,
            "lockscreenEnabled": fm.fileExists(atPath: screensaverEnabledURL.path)
        ]))
        exit(0)
    }

    if action == "disable-lockscreen" {
        if fm.fileExists(atPath: screensaverEnabledURL.path) {
            try fm.removeItem(at: screensaverEnabledURL)
        }
        let (rc, msg) = try runTool(policyToolPath, ["--disable"])
        guard rc == 0 else { fail("恢复原生锁屏策略失败：\(msg)") }
        try update("已关闭锁屏指纹解锁并恢复原生壁纸锁屏", 1)
        FileHandle.standardOutput.write(try json([
            "enabled": !fm.fileExists(atPath: sudoDisabledURL.path),
            "lockscreenEnabled": false
        ]))
        exit(0)
    }

    var fid: String? = nil
    if ["delete", "rename"].contains(action) {
        guard let text = value("--fid"), let number = UInt32(text), number > 0 else { fail("请先选择一枚指纹") }
        fid = String(number)
    }

    var extraMessage: String? = nil
    if action == "enroll" {
        _ = try runCli(["enroll", "40"])
        extraMessage = "指纹录入并加密保存成功"
    }
    if action == "verify" {
        let out = try runCli(["identify", "10000"])
        let re = try NSRegularExpression(pattern: "MATCH fid=([0-9]+)")
        if let m = re.firstMatch(in: out, range: NSRange(out.startIndex..., in: out)),
           let r = Range(m.range(at: 1), in: out) {
            let matchedId = String(out[r])
            let label = names[matchedId] ?? "指纹 #\(matchedId)"
            extraMessage = "识别成功：\(label) (#\(matchedId))"
        } else {
            extraMessage = "指纹识别通过"
        }
    }
    if action == "delete", let fid = fid {
        _ = try runCli(["remove", fid])
        names.removeValue(forKey: fid)
        try save(namesURL, json(names))
        extraMessage = "已删除指纹 #\(fid)"
    }
    if action == "rename", let fid = fid {
        guard let name = value("--name")?.trimmingCharacters(in: .whitespacesAndNewlines),
              !name.isEmpty, name.count <= 80 else {
            fail("名称需为 1 至 80 个字符")
        }
        names[fid] = name
        try save(namesURL, json(names))
        extraMessage = "已重命名为「\(name)」"
    }

    let listing = try runCli(["list"])
    let re = try NSRegularExpression(pattern: "fid=([0-9]+)")
    let ids = re.matches(in: listing, range: NSRange(listing.startIndex..., in: listing)).compactMap { m -> String? in
        guard let r = Range(m.range(at: 1), in: listing) else { return nil }
        return String(listing[r])
    }

    if action == "enable" {
        guard !ids.isEmpty else { fail("请先录入至少一枚指纹") }
        if fm.fileExists(atPath: sudoDisabledURL.path) { try fm.removeItem(at: sudoDisabledURL) }
        extraMessage = "已启用 sudo 终端指纹认证"
    }
    if action == "enable-lockscreen" {
        guard !ids.isEmpty else { fail("请先录入至少一枚指纹") }
        let (rc, msg) = try runTool(policyToolPath, ["--enable"])
        guard rc == 0 else { fail("配置锁屏指纹策略失败：\(msg)") }
        try save(screensaverEnabledURL, Data("enabled\n".utf8), 0o600)
        extraMessage = "已启用锁屏指纹解锁（保留密码回退）"
    }

    let fingerprints = ids.enumerated().map {
        ["id": $0.element, "name": names[$0.element] ?? "指纹 \($0.offset + 1)"]
    }
    var result: [String: Any] = [
        "fingerprints": fingerprints,
        "enabled": !fm.fileExists(atPath: sudoDisabledURL.path),
        "lockscreenEnabled": fm.fileExists(atPath: screensaverEnabledURL.path)
    ]
    if let msg = extraMessage { result["message"] = msg }
    try update(extraMessage ?? "完成", 1)
    FileHandle.standardOutput.write(try json(result))
} catch {
    fail(error.localizedDescription)
}
