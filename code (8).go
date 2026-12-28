package main

import (
	"fmt"
	"math"
)

type Vec2 struct {
	X, Y float64
}

func (a Vec2) Add(b Vec2) Vec2   { return Vec2{a.X + b.X, a.Y + b.Y} }
func (a Vec2) Sub(b Vec2) Vec2   { return Vec2{a.X - b.X, a.Y - b.Y} }
func (a Vec2) Scale(s float64) Vec2 { return Vec2{a.X * s, a.Y * s} }
func (a Vec2) Len() float64      { return math.Hypot(a.X, a.Y) }
func (a Vec2) Norm() Vec2 {
	l := a.Len()
	if l < 1e-6 {
		return Vec2{}
	}
	return Vec2{a.X / l, a.Y / l}
}
func (a Vec2) PerpLeft() Vec2 { return Vec2{-a.Y, a.X} }

func normalizeAngle(a float64) float64 {
	for a > math.Pi {
		a -= 2 * math.Pi
	}
	for a < -math.Pi {
		a += 2 * math.Pi
	}
	return a
}

func main() {
	const (
		dt           = 0.02
		navGain      = 3.5   // 比例航法ゲイン N
		missileSpeed = 260.0 // m/s
		maxLatAccel  = 450.0 // m/s^2
		hitRadius    = 10.0  // m
	)

	mPos := Vec2{X: 0, Y: 0}
	mVel := Vec2{X: 200, Y: 150}.Norm().Scale(missileSpeed)

	tPos := Vec2{X: 1200, Y: 800}
	tVel := Vec2{X: -120, Y: 40}

	var prevLos *float64
	simTime := 0.0

	for step := 0; step < 2000; step++ {
		simTime += dt

		// ターゲット移動（正弦波で回避運動）
		tVel.Y = 60.0 * math.Sin(simTime*1.8)
		tPos = tPos.Add(tVel.Scale(dt))

		relPos := tPos.Sub(mPos)
		dist := relPos.Len()
		if dist <= hitRadius {
			fmt.Printf("[INTERCEPT] t=%.2fs, dist=%.2fm, missile=(%.1f, %.1f)\n", simTime, dist, mPos.X, mPos.Y)
			return
		}

		losAngle := math.Atan2(relPos.Y, relPos.X)
		losRate := 0.0
		if prevLos != nil {
			losRate = normalizeAngle(losAngle-*prevLos) / dt
		}
		tmp := losAngle
		prevLos = &tmp

		relVel := tVel.Sub(mVel)
		closingSpeed := math.Max(50.0, -(relPos.X*relVel.X+relPos.Y*relVel.Y)/math.Max(dist, 1e-6))

		latMag := navGain * closingSpeed * losRate
		latMag = math.Max(-maxLatAccel, math.Min(maxLatAccel, latMag))

		latAccel := relPos.Norm().PerpLeft().Scale(latMag)
		mVel = mVel.Add(latAccel.Scale(dt)).Norm().Scale(missileSpeed)
		mPos = mPos.Add(mVel.Scale(dt))

		if step%25 == 0 {
			fmt.Printf("t=%5.2fs | dist=%7.2fm | mPos=(%6.1f, %6.1f) | losRate=%+.3f rad/s\n",
				simTime, dist, mPos.X, mPos.Y, losRate)
		}
	}
	fmt.Println("[TIMEOUT] Did not intercept within max steps.")
}
