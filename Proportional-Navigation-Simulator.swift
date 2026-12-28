import SwiftUI

struct Vec2: Equatable {
    var x: Double
    var y: Double

    static func + (lhs: Vec2, rhs: Vec2) -> Vec2 { Vec2(x: lhs.x + rhs.x, y: lhs.y + rhs.y) }
    static func - (lhs: Vec2, rhs: Vec2) -> Vec2 { Vec2(x: lhs.x - rhs.x, y: lhs.y - rhs.y) }
    static func * (lhs: Vec2, rhs: Double) -> Vec2 { Vec2(x: lhs.x * rhs, y: lhs.y * rhs) }

    var length: Double { hypot(x, y) }
    var normalized: Vec2 {
        let len = length
        return len > 1e-6 ? Vec2(x: x / len, y: y / len) : Vec2(x: 0, y: 0)
    }
    // 左回りに90度回転した単位ベクトル（横加速度の向き計算用）
    var perpLeft: Vec2 { Vec2(x: -y, y: x) }
}

struct MissileState {
    var pos: Vec2
    var vel: Vec2
    var trail: [Vec2] = []
    var hit: Bool = false
}

struct TargetState {
    var pos: Vec2
    var vel: Vec2
    var trail: [Vec2] = []
}

@Observable
final class GuidanceSimModel {
    var navConstant: Double = 3.5     // 比例航法ゲイン (N)
    var missileSpeed: Double = 240.0  // ミサイル巡航速度 (px/s)
    var maxAccel: Double = 420.0      // 最大横加速度 (px/s^2)
    var statusText: String = "追尾中"

    var missile = MissileState(pos: Vec2(x: 80, y: 320), vel: Vec2(x: 180, y: -150))
    var target = TargetState(pos: Vec2(x: 560, y: 120), vel: Vec2(x: -110, y: 45))

    private var prevLosAngle: Double?
    private let hitRadius: Double = 12.0

    init() {
        reset()
    }

    func reset() {
        missile = MissileState(
            pos: Vec2(x: 80, y: 320),
            vel: Vec2(x: 180, y: -150),
            trail: [Vec2(x: 80, y: 320)],
            hit: false
        )
        target = TargetState(
            pos: Vec2(x: 560, y: 120),
            vel: Vec2(x: -110, y: 45),
            trail: [Vec2(x: 560, y: 120)]
        )
        prevLosAngle = nil
        statusText = "追尾中"
    }

    func step(dt: Double, bounds: CGSize) {
        let clampedDt = min(dt, 0.05)
        guard !missile.hit, clampedDt > 0 else { return }

        // 1. ターゲットの移動（上下に緩やかにマニューバ）
        let t = Date().timeIntervalSinceReferenceDate
        target.vel.y = 65.0 * sin(t * 2.2)
        target.pos = target.pos + target.vel * clampedDt
        if target.pos.y < 40 || target.pos.y > max(80, bounds.height - 40) {
            target.vel.y *= -1
            target.pos.y = min(max(40, target.pos.y), max(80, bounds.height - 40))
        }
        target.trail.append(target.pos)

        // 2. 相対位置・相対速度と視線角 (LOS)
        let relPos = target.pos - missile.pos
        let dist = relPos.length
        if dist <= hitRadius {
            missile.hit = true
            missile.pos = target.pos
            statusText = "迎撃成功 (HIT)"
            return
        }

        let losAngle = atan2(relPos.y, relPos.x)
        var losRate = 0.0
        if let prev = prevLosAngle {
            var delta = losAngle - prev
            // -pi .. pi に正規化
            while delta > .pi { delta -= 2 * .pi }
            while delta < -.pi { delta += 2 * .pi }
            losRate = delta / clampedDt
        }
        prevLosAngle = losAngle

        // 3. 比例航法: a_n = N * V_c * losRate
        let relVel = target.vel - missile.vel
        let losDir = relPos.normalized
        // 接近速度 V_c (正の値になるよう符号調整)
        let closingSpeed = max(50.0, -(relPos.x * relVel.x + relPos.y * relVel.y) / max(dist, 1e-6))

        var lateralAccelMag = navConstant * closingSpeed * losRate
        lateralAccelMag = min(max(lateralAccelMag, -maxAccel), maxAccel)

        // 視線に垂直な方向へ横加速度を付与
        let lateralDir = losDir.perpLeft
        let lateralAccel = lateralDir * lateralAccelMag

        // 4. 速度更新と巡航速度への維持
        missile.vel = missile.vel + lateralAccel * clampedDt
        missile.vel = missile.vel.normalized * missileSpeed
        missile.pos = missile.pos + missile.vel * clampedDt
        missile.trail.append(missile.pos)

        // 画面外離脱判定
        if missile.pos.x < -50 || missile.pos.x > bounds.width + 50 ||
           missile.pos.y < -50 || missile.pos.y > bounds.height + 50 {
            statusText = "ターゲット見失い (MISS)"
            missile.hit = true
        }
    }
}

struct MissileGuidanceView: View {
    @State private var sim = GuidanceSimModel()
    @State private var lastTick: Date = .now

    var body: some View {
        VStack(spacing: 12) {
            HStack {
                Text("比例航法 (PN) 追尾シミュレーター")
                    .font(.headline)
                Spacer()
                Text(sim.statusText)
                    .font(.subheadline.monospaced())
                    .padding(.horizontal, 10)
                    .padding(.vertical, 4)
                    .background(.green.opacity(0.15))
                    .clipShape(Capsule())
            }

            HStack(spacing: 16) {
                VStack(alignment: .leading) {
                    Text("航法ゲイン N: \(sim.navConstant, specifier: "%.1f")")
                        .font(.caption.monospaced())
                    Slider(value: $sim.navConstant, in: 1.0...6.0, step: 0.5)
                }
                Button("リセット") {
                    sim.reset()
                    lastTick = .now
                }
                .buttonStyle(.borderedProminent)
            }

            GeometryReader { geo in
                TimelineView(.animation) { context in
                    let dt = context.date.timeIntervalSince(lastTick)
                    Canvas { ctx, size in
                        // ミサイル軌跡
                        if sim.missile.trail.count > 1 {
                            var p = Path()
                            p.addLines(sim.missile.trail.map { CGPoint(x: $0.x, y: $0.y) })
                            ctx.stroke(p, with: .color(.cyan), lineWidth: 2)
                        }
                        // ターゲット軌跡
                        if sim.target.trail.count > 1 {
                            var p = Path()
                            p.addLines(sim.target.trail.map { CGPoint(x: $0.x, y: $0.y) })
                            ctx.stroke(p, with: .color(.orange.opacity(0.8)), style: StrokeStyle(lineWidth: 1.5, dash: [5, 4]))
                        }
                        // 視線 (LOS)
                        var los = Path()
                        los.move(to: CGPoint(x: sim.missile.pos.x, y: sim.missile.pos.y))
                        los.addLine(to: CGPoint(x: sim.target.pos.x, y: sim.target.pos.y))
                        ctx.stroke(los, with: .color(.white.opacity(0.25)), lineWidth: 1)

                        // ターゲット描画
                        let tRect = CGRect(x: sim.target.pos.x - 7, y: sim.target.pos.y - 7, width: 14, height: 14)
                        ctx.fill(Path(ellipseIn: tRect), with: .color(.orange))

                        // ミサイル描画
                        let mRect = CGRect(x: sim.missile.pos.x - 6, y: sim.missile.pos.y - 6, width: 12, height: 12)
                        ctx.fill(Path(ellipseIn: mRect), with: .color(sim.missile.hit ? .red : .cyan))
                    }
                    .background(Color.black)
                    .clipShape(RoundedRectangle(cornerRadius: 10))
                    .onChange(of: context.date) { _, newDate in
                        let stepDt = newDate.timeIntervalSince(lastTick)
                        lastTick = newDate
                        sim.step(dt: stepDt, bounds: geo.size)
                    }
                }
                .onAppear {
                    _ = dt
                    lastTick = .now
                }
            }
            .frame(minHeight: 380)
        }
        .padding()
    }
}
