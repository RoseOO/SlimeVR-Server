package dev.slimevr.desktop.tracking.trackers.rebocap

import io.eiren.util.logging.LogManager
import java.util.Locale
import kotlin.math.abs
import kotlin.math.sqrt

/**
 * Host-side sensor calibration for Rebocap trackers, mirroring the Rebocap
 * app's two sensor calibration flows:
 *
 *  - gyro: collect stationary raw gyro samples (from the 0x09/0x19 frames),
 *    remap to (y, x, -z), take the mean of samples whose norm is within the
 *    20th-80th percentile (the app's get_stable_avg), and send it as the
 *    zero-rate offset (MsgSyncData cmd 2 / 0x21). This matches the app's
 *    calibrate_gyro_async, which only sends GYRO_OFFSET; acc/gyro
 *    transformation matrices are factory data and are left untouched.
 *  - magnetometer: collect raw magnetometer samples (un-whitened 0x18 frames)
 *    while the tracker is rotated, fit an ellipsoid (hard/soft iron), then
 *    send MAG_OFFSET (cmd 3 / 0x31: offset + mag_scale) and MAG_SCALE
 *    (MsgSyncDataTrans cmd 8) with the soft-iron matrix.
 *
 * All samples are fed from the dongle reader thread; HTTP requests and status
 * polls are synchronized on [lock].
 */
class RebocapCalibrator {
	private data class Request(val type: String, val node: Int, val seconds: Int)

	private class Task(val type: String, val node: Int, val startMs: Long, val endMs: Long, val seconds: Int) {
		val gyroSamples = HashMap<Int, ArrayList<DoubleArray>>()
		val magSamples = HashMap<Int, ArrayList<DoubleArray>>()
		var writing: Int = 0
	}

	private data class Result(val type: String, val ok: Boolean, val message: String, val at: Long, val json: String)

	private val lock = Any()
	private var active: Task? = null
	private val queued = ArrayDeque<Request>()
	private val results = HashMap<Int, Result>()
	/** Last magnetometer calibration successfully written to each node: (offset, mag_scale). */
	private val magCal = HashMap<Int, Pair<FloatArray, Float>>()
	private var msgId = 0x1000

	/** Current magnetometer hard-iron offset and mag_scale last applied by our calibration. */
	fun magCal(node: Int): Pair<FloatArray, Float>? = synchronized(lock) { magCal[node]?.let { Pair(it.first.copyOf(), it.second) } }

	/** Queue a calibration request. Returns null on success or an error string. */
	fun request(type: String, node: Int, seconds: Int): String? {
		val t = type.lowercase(Locale.US)
		if (t != "gyro" && t != "mag") return "type must be gyro or mag"
		if (node !in -1..14) return "node must be -1 (all) or 0..14"
		val secs = seconds.coerceIn(1, 120)
		synchronized(lock) {
			if (queued.size >= 4) return "calibration queue is full"
			queued.addLast(Request(t, node, secs))
		}
		return null
	}

	private fun nextMsg(): Int {
		msgId = (msgId + 1) and 0x7FFF
		if (msgId == 0) msgId = 1
		return msgId
	}

	fun onGyro(node: Int, gx: Int, gy: Int, gz: Int) {
		val task = synchronized(lock) { active } ?: return
		if (task.type != "gyro") return
		if (task.node != -1 && task.node != node) return
		// Native calibration consumes gyro samples remapped as (y, x, -z).
		val x = gy.toDouble()
		val y = gx.toDouble()
		val z = -gz.toDouble()
		synchronized(lock) {
			if (active !== task) return
			val list = task.gyroSamples.getOrPut(node) { ArrayList() }
			if (list.size < 20000) list.add(doubleArrayOf(x, y, z))
		}
	}

	fun onMag(node: Int, mx: Double, my: Double, mz: Double) {
		val task = synchronized(lock) { active } ?: return
		if (task.type != "mag") return
		if (task.node != -1 && task.node != node) return
		synchronized(lock) {
			if (active !== task) return
			val list = task.magSamples.getOrPut(node) { ArrayList() }
			if (list.size < 20000) list.add(doubleArrayOf(mx, my, mz))
		}
	}

	/**
	 * Advance the calibration state machine. Called from the dongle reader
	 * thread each loop; returns the host frames to write to the dongle.
	 */
	fun tick(now: Long): List<ByteArray> {
		val out = ArrayList<ByteArray>()
		while (true) {
			val task: Task
			synchronized(lock) {
				var a = active
				if (a == null) {
					val req = queued.removeFirstOrNull() ?: return out
					a = Task(req.type, req.node, now, now + req.seconds * 1000L, req.seconds)
					active = a
					LogManager.info(
						"[Rebocap] Calibration started: ${a.type} node=${if (a.node == -1) "all" else a.node.toString()} for ${a.seconds}s",
					)
				}
				if (now < a.endMs) return out
				task = a
			}
			// Task finished: compute results and build frames outside/inside lock safely.
			val frames = ArrayList<ByteArray>()
			val messages = ArrayList<String>()
			val newResults = HashMap<Int, Result>()
			val nodes = if (task.type == "gyro") task.gyroSamples.keys.toList() else task.magSamples.keys.toList()
			for (node in nodes.sorted()) {
				if (task.type == "gyro") {
					val samples = task.gyroSamples[node] ?: emptyList()
					val count = samples.size
					if (count < 10) {
						newResults[node] = Result("gyro", false, "not enough samples ($count)", now, "{\"ok\":false}")
						continue
					}
					val avg = stableAverage(samples)
					val off = floatArrayOf(avg[0].toFloat(), avg[1].toFloat(), avg[2].toFloat())
					frames.add(
						RebocapMessages.syncData(
							RebocapMessages.CMD_GYRO_OFFSET,
							node,
							nextMsg(),
							f3 = off,
							scale = 1.0f,
						),
					)
					val msg = "gyro offset [%.3f, %.3f, %.3f] from %d samples".format(Locale.US, off[0].toDouble(), off[1].toDouble(), off[2].toDouble(), count)
					messages.add("node $node: $msg")
					val json = "{\"type\":\"gyro\",\"ok\":true,\"samples\":$count,\"offset\":[${fmt(off[0])},${fmt(off[1])},${fmt(off[2])}],\"message\":\"$msg\"}"
					newResults[node] = Result("gyro", true, msg, now, json)
				} else {
					val samples = task.magSamples[node] ?: emptyList()
					val fit = fitEllipsoid(samples)
					if (fit == null) {
						val msg = "magnetometer fit failed (need richer rotation, ${samples.size} samples)"
						newResults[node] = Result("mag", false, msg, now, "{\"type\":\"mag\",\"ok\":false,\"samples\":${samples.size},\"message\":\"$msg\"}")
						continue
					}
					frames.add(
						RebocapMessages.syncData(
							RebocapMessages.CMD_MAG_OFFSET,
							node,
							nextMsg(),
							f3 = floatArrayOf(fit.offset[0].toFloat(), fit.offset[1].toFloat(), fit.offset[2].toFloat()),
							scale = fit.magScale.toFloat(),
						),
					)
					val pos = Array(3) { r -> FloatArray(3) { c -> fit.matrix[r][c].toFloat() } }
					val negDiag = floatArrayOf(fit.matrix[0][0].toFloat(), fit.matrix[1][1].toFloat(), fit.matrix[2][2].toFloat())
					frames.add(RebocapMessages.syncTrans(RebocapMessages.CMD_MAG_SCALE, node, nextMsg(), pos, negDiag))
					val offF = floatArrayOf(fit.offset[0].toFloat(), fit.offset[1].toFloat(), fit.offset[2].toFloat())
					synchronized(lock) { magCal[node] = Pair(offF, fit.magScale.toFloat()) }
					val msg = "mag offset [%.2f, %.2f, %.2f], scale %.4f, radius %.2f, residual %.3f (%d samples)".format(
						Locale.US, fit.offset[0], fit.offset[1], fit.offset[2], fit.magScale, fit.radius, fit.residual, samples.size,
					)
					messages.add("node $node: $msg")
					val matJson = (0..2).joinToString(",", "[", "]") { r ->
						(0..2).joinToString(",", "[", "]") { c -> fmt(fit.matrix[r][c]) }
					}
					val json = "{\"type\":\"mag\",\"ok\":true,\"samples\":${samples.size},\"offset\":[${fmt(fit.offset[0])},${fmt(fit.offset[1])},${fmt(fit.offset[2])}]," +
						"\"scale\":${fmt(fit.magScale)},\"radius\":${fmt(fit.radius)},\"residual\":${fmt(fit.residual)},\"matrix\":$matJson,\"message\":\"$msg\"}"
					newResults[node] = Result("mag", true, msg, now, json)
				}
			}
			if (nodes.isEmpty()) {
				messages.add("no samples received (are the trackers connected?)")
				newResults[-1] = Result(task.type, false, "no samples received", now, "{\"type\":\"${task.type}\",\"ok\":false,\"message\":\"no samples received\"}")
			} else if (task.node == -1) {
				// Aggregate summary for "all trackers" tasks, stored under key -1.
				val okNodes = newResults.filterValues { it.ok }.keys.sorted()
				val failNodes = newResults.filterValues { !it.ok }.keys.sorted()
				val okAll = failNodes.isEmpty()
				val what = if (task.type == "gyro") "gyro calibration" else "magnetometer calibration"
				val summary = "$what: ${okNodes.size}/${nodes.size} trackers OK" +
					if (failNodes.isNotEmpty()) " (failed: ${failNodes.joinToString(", ")})" else ""
				messages.add(summary)
				val failedJson = failNodes.joinToString(",", "[", "]")
				val json = "{\"type\":\"${task.type}\",\"ok\":$okAll,\"nodesOk\":${okNodes.size},\"nodesTotal\":${nodes.size},\"failedNodes\":$failedJson,\"message\":\"$summary\"}"
				newResults[-1] = Result(task.type, okAll, summary, now, json)
			}
			for (m in messages) LogManager.info("[Rebocap] Calibration result: $m")
			out.addAll(frames)
			synchronized(lock) {
				results.putAll(newResults)
				if (active === task) active = null
			}
		}
	}

	fun statusJson(): String {
		synchronized(lock) {
			val sb = StringBuilder("{")
			val a = active
			sb.append("\"active\":")
			if (a == null) {
				sb.append("null")
			} else {
				val now = System.currentTimeMillis()
				val remaining = ((a.endMs - now).coerceAtLeast(0L)) / 1000.0
				val samples = if (a.type == "gyro") a.gyroSamples.values.sumOf { it.size } else a.magSamples.values.sumOf { it.size }
				sb.append("{\"type\":\"${a.type}\",\"node\":${a.node},\"remainingSec\":${fmt(remaining)},\"samples\":$samples}")
			}
			sb.append(",\"last\":{")
			var first = true
			for ((node, r) in results.entries.sortedBy { it.key }) {
				if (!first) sb.append(",")
				first = false
				sb.append("\"$node\":").append(r.json)
			}
			sb.append("}}")
			return sb.toString()
		}
	}

	private fun fmt(v: Double): String = String.format(Locale.US, "%.6f", v)
	private fun fmt(v: Float): String = String.format(Locale.US, "%.6f", v.toDouble())

	/** Linear-interpolated percentile (numpy default), p in 0..100. */
	private fun percentile(values: DoubleArray, p: Double): Double {
		if (values.isEmpty()) return 0.0
		val sorted = values.copyOf().also { it.sort() }
		val pos = (sorted.size - 1) * p / 100.0
		val lo = kotlin.math.floor(pos).toInt()
		val hi = kotlin.math.ceil(pos).toInt()
		if (lo == hi) return sorted[lo]
		val frac = pos - lo
		return sorted[lo] * (1.0 - frac) + sorted[hi] * frac
	}

	/** App's get_stable_avg: mean of rows whose norm is within the 20th-80th percentile. */
	private fun stableAverage(samples: List<DoubleArray>): DoubleArray {
		val norms = DoubleArray(samples.size) { i ->
			val s = samples[i]
			sqrt(s[0] * s[0] + s[1] * s[1] + s[2] * s[2])
		}
		val lo = percentile(norms, 20.0)
		val hi = percentile(norms, 80.0)
		var n = 0
		val sum = DoubleArray(3)
		for (i in samples.indices) {
			if (norms[i] < lo || norms[i] > hi) continue
			val s = samples[i]
			sum[0] += s[0]
			sum[1] += s[1]
			sum[2] += s[2]
			n++
		}
		if (n == 0) {
			for (s in samples) {
				sum[0] += s[0]
				sum[1] += s[1]
				sum[2] += s[2]
			}
			n = samples.size
		}
		return doubleArrayOf(sum[0] / n, sum[1] / n, sum[2] / n)
	}

	// ---------------------------------------------------------------- math ----

	data class Fit(val offset: DoubleArray, val matrix: Array<DoubleArray>, val magScale: Double, val radius: Double, val residual: Double)

	companion object {
		private fun solveLinear(aIn: Array<DoubleArray>, bIn: DoubleArray): DoubleArray? {
			val n = bIn.size
			val a = Array(n) { aIn[it].copyOf() }
			val b = bIn.copyOf()
			for (col in 0 until n) {
				var piv = col
				for (r in col + 1 until n) if (abs(a[r][col]) > abs(a[piv][col])) piv = r
				if (abs(a[piv][col]) < 1e-12) return null
				if (piv != col) {
					val tmp = a[col]; a[col] = a[piv]; a[piv] = tmp
					val tb = b[col]; b[col] = b[piv]; b[piv] = tb
				}
				val d = a[col][col]
				for (r in col + 1 until n) {
					val f = a[r][col] / d
					if (f == 0.0) continue
					for (c in col until n) a[r][c] -= f * a[col][c]
					b[r] -= f * b[col]
				}
			}
			val x = DoubleArray(n)
			for (r in n - 1 downTo 0) {
				var s = b[r]
				for (c in r + 1 until n) s -= a[r][c] * x[c]
				x[r] = s / a[r][r]
			}
			return x
		}

		/** Jacobi eigen-decomposition of a symmetric 3x3 matrix; returns (values, vectors as columns). */
		private fun eigenSym3(mIn: Array<DoubleArray>): Pair<DoubleArray, Array<DoubleArray>> {
			val a = Array(3) { mIn[it].copyOf() }
			val v = Array(3) { i -> DoubleArray(3) { j -> if (i == j) 1.0 else 0.0 } }
			for (iter in 0 until 50) {
				var p = 0; var q = 1; var max = abs(a[0][1])
				if (abs(a[0][2]) > max) { max = abs(a[0][2]); p = 0; q = 2 }
				if (abs(a[1][2]) > max) { max = abs(a[1][2]); p = 1; q = 2 }
				if (max < 1e-14) break
				val app = a[p][p]; val aqq = a[q][q]; val apq = a[p][q]
				val phi = 0.5 * kotlin.math.atan2(2.0 * apq, aqq - app)
				val c = kotlin.math.cos(phi); val s = kotlin.math.sin(phi)
				for (k in 0 until 3) {
					val akp = a[k][p]; val akq = a[k][q]
					a[k][p] = c * akp - s * akq
					a[k][q] = s * akp + c * akq
				}
				for (k in 0 until 3) {
					val apk = a[p][k]; val aqk = a[q][k]
					a[p][k] = c * apk - s * aqk
					a[q][k] = s * apk + c * aqk
				}
				for (k in 0 until 3) {
					val vkp = v[k][p]; val vkq = v[k][q]
					v[k][p] = c * vkp - s * vkq
					v[k][q] = s * vkp + c * vkq
				}
			}
			return Pair(doubleArrayOf(a[0][0], a[1][1], a[2][2]), v)
		}

		fun fitEllipsoid(samples: List<DoubleArray>): Fit? {
			if (samples.size < 60) return null
			// Work in mean-centered coordinates for conditioning.
			val meanP = DoubleArray(3)
			for (p in samples) {
				meanP[0] += p[0]; meanP[1] += p[1]; meanP[2] += p[2]
			}
			meanP[0] /= samples.size; meanP[1] /= samples.size; meanP[2] /= samples.size
			// Fit x^T Q x + L.x = 1 via least squares on 9 parameters.
			val a = Array(9) { DoubleArray(9) }
			val b = DoubleArray(9)
			for (p in samples) {
				val x = p[0] - meanP[0]; val y = p[1] - meanP[1]; val z = p[2] - meanP[2]
				val row = doubleArrayOf(x * x, y * y, z * z, x * y, x * z, y * z, x, y, z)
				for (i in 0 until 9) {
					b[i] += row[i]
					for (j in 0 until 9) a[i][j] += row[i] * row[j]
				}
			}
			// tiny regularisation for numerical stability
			var trace = 0.0
			for (i in 0 until 9) trace += a[i][i]
			for (i in 0 until 9) a[i][i] += 1e-12 * trace
			val u = solveLinear(a, b) ?: return null
			val q = arrayOf(
				doubleArrayOf(u[0], u[3] / 2, u[4] / 2),
				doubleArrayOf(u[3] / 2, u[1], u[5] / 2),
				doubleArrayOf(u[4] / 2, u[5] / 2, u[2]),
			)
			val l = doubleArrayOf(u[6], u[7], u[8])
			val negHalfL = doubleArrayOf(-0.5 * l[0], -0.5 * l[1], -0.5 * l[2])
			val centerRel = solveLinear(q, negHalfL) ?: return null
			val center = doubleArrayOf(centerRel[0] + meanP[0], centerRel[1] + meanP[1], centerRel[2] + meanP[2])
			val qc = doubleArrayOf(
				q[0][0] * centerRel[0] + q[0][1] * centerRel[1] + q[0][2] * centerRel[2],
				q[1][0] * centerRel[0] + q[1][1] * centerRel[1] + q[1][2] * centerRel[2],
				q[2][0] * centerRel[0] + q[2][1] * centerRel[1] + q[2][2] * centerRel[2],
			)
			val k = 1.0 + centerRel[0] * qc[0] + centerRel[1] * qc[1] + centerRel[2] * qc[2]
			if (abs(k) < 1e-12 || k.isNaN() || k.isInfinite()) return null
			val m = Array(3) { r -> DoubleArray(3) { c -> q[r][c] / k } }
			val (vals, vecs) = eigenSym3(m)
			if (vals.any { !(it > 1e-12) || it.isNaN() || it.isInfinite() }) return null
			// S = M^(1/2) = V diag(sqrt(lambda)) V^T
			val s = Array(3) { r ->
				DoubleArray(3) { c ->
					var acc = 0.0
					for (i in 0 until 3) acc += vecs[r][i] * sqrt(vals[i]) * vecs[c][i]
					acc
				}
			}
			val radii = DoubleArray(3) { 1.0 / sqrt(vals[it]) }
			val radius = (radii[0] + radii[1] + radii[2]) / 3.0
			if (!(radius > 1e-6) || radius.isNaN() || radius.isInfinite()) return null
			val t = Array(3) { r -> DoubleArray(3) { c -> s[r][c] * radius } }
			val magScale = 1.0 / (0.0015 * radius)
			if (magScale < 0.2 || magScale > 20.0) return null
			// residual: spread of normalized radius around 1
			var sum = 0.0
			var sumSq = 0.0
			var n = 0
			for (p in samples) {
				val vx = p[0] - center[0]; val vy = p[1] - center[1]; val vz = p[2] - center[2]
				val nx = t[0][0] * vx + t[0][1] * vy + t[0][2] * vz
				val ny = t[1][0] * vx + t[1][1] * vy + t[1][2] * vz
				val nz = t[2][0] * vx + t[2][1] * vy + t[2][2] * vz
				val r = sqrt(nx * nx + ny * ny + nz * nz) / radius
				if (r > 3.0) continue // ignore wild outliers
				sum += r; sumSq += r * r; n++
			}
			if (n < 40) return null
			val mean = sum / n
			val residual = sqrt((sumSq / n - mean * mean).coerceAtLeast(0.0)) + abs(1.0 - mean)
			if (residual > 0.5) return null
			return Fit(center, t, magScale, radius, residual)
		}
	}
}
