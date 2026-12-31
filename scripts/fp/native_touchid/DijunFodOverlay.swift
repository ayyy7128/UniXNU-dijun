// SPDX-License-Identifier: BSD-2-Clause-Patent
// DijunFodOverlay.swift — Click-through on-screen ultrasonic FOD target ring for Xiaomi 15S Pro (dijun).
// Watches kern.jinghu_fp_fod (bits[3:0]=mode: 0=off,1=enroll,2=match; bit[4]=finger_down)
// and displays a glowing target ring at the exact DTS ultrasonic sensor location (720, 2502 on 1440x3200).

import Cocoa
import Darwin

final class FodRingView: NSView {
    var mode: Int = 0
    var fingerDown: Bool = false
    var pulsePhase: CGFloat = 0.0

    override var isOpaque: Bool { false }

    override func draw(_ dirtyRect: NSRect) {
        NSColor.clear.setFill()
        dirtyRect.fill()

        guard mode != 0 else { return }
        let b = bounds
        let center = NSPoint(x: b.midX, y: b.midY + 8.0)
        let baseR: CGFloat = 54.0

        let accent: NSColor = fingerDown
            ? NSColor(calibratedRed: 0.08, green: 0.96, blue: 0.56, alpha: 1.0)
            : (mode == 1
                ? NSColor(calibratedRed: 0.16, green: 0.78, blue: 1.0, alpha: 1.0)
                : NSColor(calibratedRed: 0.30, green: 0.85, blue: 1.0, alpha: 1.0))

        // Translucent dark backdrop so ring stands out on both light & dark macOS sheets
        let bgPath = NSBezierPath(ovalIn: NSRect(x: center.x - baseR - 6, y: center.y - baseR - 6,
                                                 width: (baseR + 6) * 2, height: (baseR + 6) * 2))
        NSColor(calibratedWhite: 0.04, alpha: fingerDown ? 0.58 : 0.42).setFill()
        bgPath.fill()

        // Animated breathing outer halo
        let haloDelta = fingerDown ? 6.0 : (3.0 * sin(pulsePhase))
        let haloR = baseR + 4.0 + haloDelta
        let haloPath = NSBezierPath(ovalIn: NSRect(x: center.x - haloR, y: center.y - haloR,
                                                   width: haloR * 2, height: haloR * 2))
        haloPath.lineWidth = fingerDown ? 4.5 : 2.5
        accent.withAlphaComponent(fingerDown ? 0.65 : 0.35).setStroke()
        haloPath.stroke()

        // Crisp main sensor ring (matches DTS 226px / 2x = 113pt ultrasonic die outline)
        let mainPath = NSBezierPath(ovalIn: NSRect(x: center.x - baseR, y: center.y - baseR,
                                                   width: baseR * 2, height: baseR * 2))
        mainPath.lineWidth = fingerDown ? 4.0 : 3.0
        accent.setStroke()
        mainPath.stroke()

        // Concentric fingerprint ridges icon inside the ring
        let ridgeColor = accent.withAlphaComponent(fingerDown ? 0.95 : 0.78)
        ridgeColor.setStroke()
        let radii: [CGFloat] = [12, 20, 28, 36]
        for (idx, r) in radii.enumerated() {
            let p = NSBezierPath()
            p.lineWidth = 2.4
            p.lineCapStyle = .round
            let startDeg: CGFloat = (idx % 2 == 0) ? -35 : -50
            let endDeg: CGFloat = (idx % 2 == 0) ? 215 : 230
            p.appendArc(withCenter: center, radius: r, startAngle: startDeg, endAngle: endDeg, clockwise: false)
            p.stroke()
        }

        // Compact status pill below ring
        let label = fingerDown
            ? (mode == 1 ? "正在采集指纹…" : "正在验证指纹…")
            : (mode == 1 ? "请按压此处录入" : "轻按此处解锁")
        let attrs: [NSAttributedString.Key: Any] = [
            .font: NSFont.systemFont(ofSize: 12, weight: .semibold),
            .foregroundColor: NSColor.white.withAlphaComponent(0.95),
        ]
        let str = NSAttributedString(string: label, attributes: attrs)
        let sz = str.size()
        let pillRect = NSRect(x: b.midX - sz.width / 2 - 10, y: 4, width: sz.width + 20, height: sz.height + 6)
        let pill = NSBezierPath(roundedRect: pillRect, xRadius: 9, yRadius: 9)
        NSColor(calibratedWhite: 0.05, alpha: 0.72).setFill()
        pill.fill()
        str.draw(at: NSPoint(x: b.midX - sz.width / 2, y: 7))
    }
}

final class FodOverlayApp: NSObject, NSApplicationDelegate {
    private var panel: NSPanel!
    private var ringView: FodRingView!
    private var timer: Timer?
    private var lastMode: Int = 0
    private var lastDown: Bool = false

    private func readSysctlInt(_ name: String, defaultValue: Int32 = 0) -> Int32 {
        var val: Int32 = defaultValue
        var sz = MemoryLayout<Int32>.size
        if sysctlbyname(name, &val, &sz, nil, 0) != 0 {
            return defaultValue
        }
        return val
    }

    private func computeOverlayOrigin(size: NSSize) -> NSPoint {
        let frame = NSScreen.main?.frame ?? NSRect(x: 0, y: 0, width: 720, height: 1600)
        let rot = Int(readSysctlInt("kern.jinghu_touch_cmd", defaultValue: 0)) & 3
        let u: CGFloat = 720.0 / 1440.0
        let v: CGFloat = 2502.0 / 3200.0
        let sx: CGFloat
        let syTop: CGFloat
        switch rot {
        case 1:  sx = 1.0 - v; syTop = u
        case 2:  sx = 1.0 - u; syTop = 1.0 - v
        case 3:  sx = v;       syTop = 1.0 - u
        default: sx = u;       syTop = v
        }
        let cx = frame.origin.x + sx * frame.size.width
        let cy = frame.origin.y + (1.0 - syTop) * frame.size.height
        return NSPoint(x: cx - size.width / 2.0, y: cy - size.height / 2.0 - 8.0)
    }

    func applicationDidFinishLaunching(_ notification: Notification) {
        let size = NSSize(width: 176, height: 176)
        let origin = computeOverlayOrigin(size: size)
        panel = NSPanel(
            contentRect: NSRect(origin: origin, size: size),
            styleMask: [.borderless, .nonactivatingPanel],
            backing: .buffered,
            defer: false
        )
        panel.isOpaque = false
        panel.backgroundColor = .clear
        panel.hasShadow = false
        panel.ignoresMouseEvents = true
        panel.hidesOnDeactivate = false
        panel.level = NSWindow.Level(rawValue: Int(CGWindowLevelForKey(.screenSaverWindow)) + 1)
        panel.collectionBehavior = [.canJoinAllSpaces, .fullScreenAuxiliary, .stationary, .ignoresCycle]

        ringView = FodRingView(frame: NSRect(origin: .zero, size: size))
        panel.contentView = ringView
        panel.orderOut(nil)

        timer = Timer.scheduledTimer(withTimeInterval: 0.04, repeats: true) { [weak self] _ in
            self?.tick()
        }
    }

    private func tick() {
        let raw = readSysctlInt("kern.jinghu_fp_fod", defaultValue: 0)
        let mode = Int(raw & 0xF)
        let down = ((raw >> 4) & 1) != 0

        if mode == 0 {
            if lastMode != 0 {
                panel.orderOut(nil)
                lastMode = 0
                lastDown = false
            }
            return
        }

        if lastMode == 0 {
            let sz = panel.frame.size
            panel.setFrameOrigin(computeOverlayOrigin(size: sz))
            panel.orderFrontRegardless()
        }
        ringView.mode = mode
        ringView.fingerDown = down
        ringView.pulsePhase += 0.16
        ringView.needsDisplay = true
        lastMode = mode
        lastDown = down
    }
}

let app = NSApplication.shared
app.setActivationPolicy(.accessory)
let delegate = FodOverlayApp()
app.delegate = delegate
app.run()
