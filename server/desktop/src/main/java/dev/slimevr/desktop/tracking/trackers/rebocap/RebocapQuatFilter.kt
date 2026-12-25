package dev.slimevr.desktop.tracking.trackers.rebocap

import kotlin.math.abs
import kotlin.math.acos
import kotlin.math.sqrt

/** Unit quaternion helpers (w, x, y, z), matching the bridge implementation. */
data class Quart(val w: Double, val x: Double, val y: Double, val z: Double) {
	fun normalized(): Quart? {
		val n = sqrt(w * w + x * x + y * y + z * z)
		if (n < 1e-6) return null
		return Quart(w / n, x / n, y / n, z / n)
	}

	operator fun unaryMinus() = Quart(-w, -x, -y, -z)

	operator fun times(o: Quart) = Quart(
		w * o.w - x * o.x - y * o.y - z * o.z,
		w * o.x + x * o.w + y * o.z - z * o.y,
		w * o.y - x * o.z + y * o.w + z * o.x,
		w * o.z + x * o.y - y * o.x + z * o.w,
	)

	fun angleTo(o: Quart): Double {
		val d = abs(w * o.w + x * o.x + y * o.y + z * o.z)
		return Math.toDegrees(2.0 * acos(minOf(1.0, d)))
	}
}

/**
 * Rebocap tracker quaternion -> SlimeVR world quaternion.
 *
 * The (un-whitened) tracker quaternion is a proper right-handed body -> earth
 * rotation with the earth frame Z-up.  SlimeVR's IMU/UDP trackers also report a
 * Z-up earth frame, and the server converts it to its Y-up right-handed world
 * with AXES_OFFSET = R_x(-90 deg) (`AXES_OFFSET.times(rot)` in TrackersUDPServer).
 * Apply the same proper rotation here; no mirroring is involved.  The remaining
 * difference is a constant mounting orientation, which SlimeVR's mounting
 * calibration / yaw reset absorbs.
 */
fun rebocapToSlimeVR(q: Quart): Quart {
	// R_x(-90 deg) = (cos(-45), sin(-45), 0, 0) = (SQRT_HALF, -SQRT_HALF, 0, 0)
	val worldFix = Quart(SQRT_HALF, -SQRT_HALF, 0.0, 0.0)
	// Rebocap's body frame has its local +Z pointing down (the blue axis) and its
	// lateral (pitch) axis reversed relative to SlimeVR's tracker frame, while the
	// front/back axis matches.  That is a 180 deg rotation about the body Y axis:
	// X -> -X, Y -> Y, Z -> -Z.  Right-multiplying by it makes pitch up/down and
	// the blue +Z axis match the physical device (and keep pitch about the lateral
	// axis instead of turning it into roll).
	val bodyFix = Quart(0.0, 0.0, 1.0, 0.0)
	return worldFix * q * bodyFix
}

private val SQRT_HALF = sqrt(0.5)

/**
 * Cleans up tracker quaternion glitches seen during motion: a subset of the
 * four components can have its sign flipped (sometimes for several frames)
 * and there are occasional single-frame outliers / jumps.
 *
 *  1. pick the component-sign variant closest to the current output,
 *  2. accept it when it is within [gateDeg] of the current output,
 *  3. otherwise hold the last good orientation until the new orientation is
 *     confirmed for [confirmFrames] self-consistent samples, or until
 *     [holdTimeout] frames passed so real fast motion can get through.
 */
class RebocapQuatFilter(
	private val gateDeg: Double = 28.0,
	private val confirmFrames: Int = 3,
	private val pairDeg: Double = 16.0,
	private val holdTimeout: Int = 25,
) {
	private var current: Quart? = null
	private val pending = ArrayList<Quart>()

	fun update(raw: Quart): Quart? {
		val q = raw.normalized() ?: return current
		val cur = current ?: run {
			current = q
			return q
		}
		val u = nearestSign(q, cur)
		if (u.angleTo(cur) <= gateDeg) {
			current = u
			pending.clear()
			return u
		}
		pending.add(u)
		if (pending.size >= confirmFrames) {
			val window = pending.subList(pending.size - confirmFrames, pending.size)
			var ok = true
			for (a in window.indices) {
				for (b in a + 1 until window.size) {
					if (window[a].angleTo(window[b]) > pairDeg) ok = false
				}
			}
			if (ok) {
				current = window.last()
				pending.clear()
				return current
			}
		}
		if (pending.size >= holdTimeout) {
			current = pending.last()
			pending.clear()
			return current
		}
		return current
	}

	private fun nearestSign(q: Quart, ref: Quart): Quart {
		var best = q
		var bestDot = -1.0
		for (sw in 1 downTo -1 step 2) {
			for (sx in 1 downTo -1 step 2) {
				for (sy in 1 downTo -1 step 2) {
					for (sz in 1 downTo -1 step 2) {
						val c = Quart(q.w * sw, q.x * sx, q.y * sy, q.z * sz)
						val d = abs(c.w * ref.w + c.x * ref.x + c.y * ref.y + c.z * ref.z)
						if (d > bestDot) {
							bestDot = d
							best = c
						}
					}
				}
			}
		}
		return if (best.w * ref.w + best.x * ref.x + best.y * ref.y + best.z * ref.z < 0) -best else best
	}
}
