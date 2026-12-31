// SPDX-License-Identifier: BSD-2-Clause-Patent
// Native macOS GUI App for Xiaomi Pad 7 Ultra (jinghu) Side Fingerprint Management.
import AppKit
import Foundation
import Darwin

final class FingerprintApp: NSObject, NSApplicationDelegate, NSTableViewDataSource, NSTableViewDelegate {
    var window: NSWindow!
    let table = NSTableView()
    let progress = NSProgressIndicator()
    let status = NSTextField(labelWithString: "正在连接小米平板 7 Ultra 指纹系统服务…")
    let sudoToggle = NSButton(checkboxWithTitle: "启用终端 sudo 指纹认证（关闭时回退密码）", target: nil, action: nil)
    let lockToggle = NSButton(checkboxWithTitle: "启用锁屏一触即解（保留原生壁纸锁屏与密码回退，息屏/锁屏轻触侧边键解锁）", target: nil, action: nil)

    var rows = [[String: String]]()
    var buttons = [NSButton]()
    var busy = false
    var timer: Timer?
    var request = ""

    func applicationDidFinishLaunching(_ notification: Notification) {
        window = NSWindow(
            contentRect: NSRect(x: 0, y: 0, width: 680, height: 510),
            styleMask: [.titled, .closable, .miniaturizable],
            backing: .buffered,
            defer: false
        )
        window.title = "Xiaomi Fingerprint"
        window.center()

        let stack = NSStackView()
        stack.orientation = .vertical
        stack.alignment = .leading
        stack.spacing = 14
        stack.translatesAutoresizingMaskIntoConstraints = false
        window.contentView!.addSubview(stack)
        NSLayoutConstraint.activate([
            stack.leadingAnchor.constraint(equalTo: window.contentView!.leadingAnchor, constant: 24),
            stack.trailingAnchor.constraint(equalTo: window.contentView!.trailingAnchor, constant: -24),
            stack.topAnchor.constraint(equalTo: window.contentView!.topAnchor, constant: 22),
            stack.bottomAnchor.constraint(equalTo: window.contentView!.bottomAnchor, constant: -22)
        ])

        let title = NSTextField(labelWithString: "小米平板 7 Ultra · 侧边指纹管理")
        title.font = .boldSystemFont(ofSize: 20)
        stack.addArrangedSubview(title)

        let subtitle = NSTextField(labelWithString: "Goodix 3956 · MiTEE TrustZone 硬件加密存储 · 最多 5 枚指纹")
        subtitle.font = .systemFont(ofSize: 12)
        subtitle.textColor = .secondaryLabelColor
        stack.addArrangedSubview(subtitle)

        let column = NSTableColumn(identifier: NSUserInterfaceItemIdentifier("finger"))
        column.title = "已录入指纹"
        column.width = 610
        table.addTableColumn(column)
        table.dataSource = self
        table.delegate = self
        table.rowHeight = 32
        let scroll = NSScrollView()
        scroll.documentView = table
        scroll.hasVerticalScroller = true
        scroll.heightAnchor.constraint(equalToConstant: 185).isActive = true
        scroll.widthAnchor.constraint(equalToConstant: 632).isActive = true
        stack.addArrangedSubview(scroll)

        let bar = NSStackView()
        bar.orientation = .horizontal
        bar.spacing = 10
        for (name, action) in [
            ("刷新", #selector(refresh)),
            ("录入指纹", #selector(enroll)),
            ("测试识别", #selector(verifyFinger)),
            ("重命名", #selector(rename)),
            ("删除", #selector(deleteFinger)),
            ("锁定屏幕", #selector(lockScreen))
        ] {
            let b = NSButton(title: name, target: self, action: action)
            b.bezelStyle = .rounded
            buttons.append(b)
            bar.addArrangedSubview(b)
        }
        stack.addArrangedSubview(bar)

        sudoToggle.target = self
        sudoToggle.action = #selector(toggleSudo)
        stack.addArrangedSubview(sudoToggle)

        lockToggle.target = self
        lockToggle.action = #selector(toggleLockscreen)
        stack.addArrangedSubview(lockToggle)

        progress.isIndeterminate = false
        progress.minValue = 0
        progress.maxValue = 1
        progress.widthAnchor.constraint(equalToConstant: 632).isActive = true
        stack.addArrangedSubview(progress)

        status.lineBreakMode = .byWordWrapping
        status.maximumNumberOfLines = 3
        status.widthAnchor.constraint(equalToConstant: 632).isActive = true
        stack.addArrangedSubview(status)

        window.makeKeyAndOrderFront(nil)
        NSApp.activate(ignoringOtherApps: true)
        perform("list")
    }

    func applicationShouldTerminateAfterLastWindowClosed(_ sender: NSApplication) -> Bool { true }

    func numberOfRows(in tableView: NSTableView) -> Int { rows.count }

    func tableView(_ tableView: NSTableView, viewFor tableColumn: NSTableColumn?, row: Int) -> NSView? {
        let name = rows[row]["name"] ?? "指纹"
        let id = rows[row]["id"] ?? ""
        let label = NSTextField(labelWithString: "  \(name)    #\(id)")
        label.font = .systemFont(ofSize: 13)
        return label
    }

    func selected() -> [String: String]? {
        let i = table.selectedRow
        if i < 0 || i >= rows.count {
            status.stringValue = "请先在列表中选择一枚指纹"
            return nil
        }
        return rows[i]
    }

    func setBusy(_ value: Bool) {
        busy = value
        buttons.forEach { $0.isEnabled = !value }
        sudoToggle.isEnabled = !value
        lockToggle.isEnabled = !value
    }

    func perform(_ action: String, _ more: [String] = []) {
        guard !busy else { return }
        setBusy(true)
        request = UUID().uuidString
        progress.doubleValue = 0
        status.stringValue = "正在连接指纹系统服务…"
        let args = [action, "--request", request] + more
        let prevSudo = sudoToggle.state
        let prevLock = lockToggle.state
        let current = request

        timer = Timer.scheduledTimer(withTimeInterval: 0.15, repeats: true) { [weak self] _ in
            guard let self = self,
                  let data = try? Data(contentsOf: URL(fileURLWithPath: "/var/run/jinghu-fp-ui-\(getuid()).json")),
                  let item = (try? JSONSerialization.jsonObject(with: data)) as? [String: Any],
                  item["request"] as? String == current else { return }
            self.status.stringValue = item["text"] as? String ?? "处理中…"
            self.progress.doubleValue = item["progress"] as? Double ?? 0
        }

        DispatchQueue.global(qos: .userInitiated).async {
            var result: String?
            var errorText: String?
            do {
                result = try fpRequest(args)
            } catch {
                errorText = error.localizedDescription
            }
            DispatchQueue.main.async {
                self.timer?.invalidate()
                self.timer = nil
                self.setBusy(false)
                if let result = result,
                   let data = result.data(using: .utf8),
                   let state = (try? JSONSerialization.jsonObject(with: data)) as? [String: Any] {
                    if let updated = state["fingerprints"] as? [[String: String]] {
                        self.rows = updated
                    }
                    self.table.reloadData()
                    if let en = state["enabled"] as? Bool {
                        self.sudoToggle.state = en ? .on : .off
                    }
                    if let lk = state["lockscreenEnabled"] as? Bool {
                        self.lockToggle.state = lk ? .on : .off
                    }
                    self.progress.doubleValue = 1
                    if let msg = state["message"] as? String, !msg.isEmpty {
                        self.status.stringValue = "\(msg) · 已录入 \(self.rows.count)/5 枚"
                    } else {
                        self.status.stringValue = "就绪 · 已录入 \(self.rows.count)/5 枚指纹"
                    }
                } else {
                    self.progress.doubleValue = 0
                    self.status.stringValue = errorText ?? "操作未完成，请检查指纹服务状态"
                    if action == "enable" || action == "disable" {
                        self.sudoToggle.state = prevSudo == .on ? .off : .on
                    }
                    if action == "enable-lockscreen" || action == "disable-lockscreen" {
                        self.lockToggle.state = prevLock == .on ? .off : .on
                    }
                }
            }
        }
    }

    @objc func lockScreen() {
        guard !busy else { return }
        guard let handle = dlopen("/System/Library/PrivateFrameworks/login.framework/login", RTLD_LAZY),
              let symbol = dlsym(handle, "SACLockScreenImmediate") else {
            status.stringValue = "系统锁屏接口不可用，请使用系统菜单锁定屏幕"
            return
        }
        typealias Lock = @convention(c) () -> Void
        unsafeBitCast(symbol, to: Lock.self)()
        dlclose(handle)
    }

    @objc func refresh() { perform("list") }

    @objc func enroll() {
        if rows.count >= 5 {
            status.stringValue = "最多可录入 5 枚指纹，请先删除一枚"
            return
        }
        perform("enroll")
    }

    @objc func verifyFinger() {
        if rows.isEmpty {
            status.stringValue = "尚未录入指纹，请先点击「录入指纹」"
            return
        }
        perform("verify")
    }

    @objc func rename() {
        guard let row = selected(), let fid = row["id"] else { return }
        let alert = NSAlert()
        alert.messageText = "重命名指纹"
        let input = NSTextField(frame: NSRect(x: 0, y: 0, width: 260, height: 24))
        input.stringValue = row["name"] ?? ""
        alert.accessoryView = input
        alert.addButton(withTitle: "保存")
        alert.addButton(withTitle: "取消")
        if alert.runModal() == .alertFirstButtonReturn {
            perform("rename", ["--fid", fid, "--name", input.stringValue])
        }
    }

    @objc func deleteFinger() {
        guard let row = selected(), let fid = row["id"] else { return }
        let alert = NSAlert()
        alert.messageText = "删除所选指纹？"
        alert.informativeText = "删除后该指纹将无法继续用于认证。"
        alert.addButton(withTitle: "删除")
        alert.addButton(withTitle: "取消")
        if alert.runModal() == .alertFirstButtonReturn {
            perform("delete", ["--fid", fid])
        }
    }

    @objc func toggleSudo() {
        perform(sudoToggle.state == .on ? "enable" : "disable")
    }

    @objc func toggleLockscreen() {
        perform(lockToggle.state == .on ? "enable-lockscreen" : "disable-lockscreen")
    }
}

let app = NSApplication.shared
let delegate = FingerprintApp()
app.delegate = delegate
app.setActivationPolicy(.regular)
app.run()
