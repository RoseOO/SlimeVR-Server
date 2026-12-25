package dev.slimevr.desktop.tracking.trackers.rebocap

import dev.slimevr.VRServer
import dev.slimevr.tracking.trackers.Tracker
import dev.slimevr.tracking.trackers.TrackerPosition
import dev.slimevr.tracking.trackers.TrackerStatus
import dev.slimevr.tracking.trackers.rebocap.RebocapDevice
import dev.slimevr.tracking.trackers.udp.IMUType
import dev.slimevr.tracking.trackers.udp.MagnetometerStatus
import dev.slimevr.tracking.trackers.udp.TrackerDataType
import io.eiren.util.logging.LogManager
import io.github.axisangles.ktmath.Quaternion
import io.github.axisangles.ktmath.Vector3
import java.io.ByteArrayOutputStream
import java.io.IOException
import java.util.concurrent.ConcurrentHashMap
import java.util.function.Consumer

/**
 * Reads the Rebocap RX USB dongle (WinUSB, VID 248A:PID 8002) directly and
 * registers each Rebocap tracker as a native SlimeVR tracker. No Rebocap
 * software, driver, bridge or UDP emulation is involved.
 *
 * Wire protocol (36-byte frames: AE AE <32-byte body> FA FA), as verified against
 * the Rebocap native core (analysis/decomp_native_report.md):
 *   body[0]     0x18 (any type with low nibble 8) = live IMU frame (~60 Hz per node)
 *   body[2]     Rebocap node number 0..14
 *   body[6..29] XOR-whitened: un-whiten with a 16-byte pad = body[0x0b..0x1a] of
 *               the node's latest 0x09/0x19 frame, plus the u16 key at body[0x1e..0x1f].
 *               After un-whitening:
 *   body[6..13] quaternion W,X,Y,Z (4x int16 LE, /30000, norm must be 0.99..1.01)
 *   body[14..19] accelerometer X,Y,Z (int16 LE, remapped (y,x,-z) by Rebocap)
 *   body[20..25] magnetometer X,Y,Z (int16 LE, ~0.0015 gauss per count)
 *   0x09/0x19 frames carry the 16-byte chip id (whitening pad) at body[0x0b..0x1a],
 *   raw gyro at body[4..6] and RSSI (signed int8) at body[8].
 *   Status frame 0xE9 (dongle fw v10) / 0xF9 (v9): body[0x15..0x16] = signed 13-bit
 *   battery value (x0.05 = percent), body[0x17..0x18] = tracker fw version (u16 LE).
 *
 * Host -> dongle: 0x27 to the dongle itself (target 0xC8, 180 s host-presence
 * lease) every 15 s. 0x20 activate_node is a unicast tracker handshake whose
 * 22-byte payload is a device-bound registration credential that is not
 * available here; neither 0x20 nor 0x27 can revive a tracker halted by 0x07
 * shutdown/restart (physical power-on is required).
 */
class RebocapTrackerManager(name: String, private val trackersConsumer: Consumer<Tracker>) : Thread(name) {
	private class NodeState(var node: Int) {
		/** 16-byte whitening pad = body[0x0b..0x1a] of the latest 0x09/0x19 frame. */
		@Volatile
		var chipPad: ByteArray? = null
		var lastQ: Quart? = null
		@Volatile
		var device: RebocapDevice? = null
		@Volatile
		var tracker: Tracker? = null
		@Volatile
		var fw: Int? = null
		@Volatile
		var batteryPct: Float? = null
		@Volatile
		var rssi: Int? = null
		var rssiEwma: Float = -80f
		@Volatile
		var magUT: FloatArray? = null
		@Volatile
		var rawMag: IntArray? = null
		@Volatile
		var gyroRaw: IntArray? = null
		@Volatile
		var reportedRgb: IntArray? = null
		@Volatile
		var outQuat: Quart? = null
		@Volatile
		var accelTotalG: Float = 0f
		@Volatile
		var linAccelG: Float = 0f
		@Volatile
		var peakAccelG: Float = 0f
		@Volatile
		var frameCount: Long = 0
		var peakAccelAt: Long = 0
		var lastAccelLog: Long = 0
		var lastSeen: Long = 0
		// Tracker-reported calibration, parsed from periodic 0x0a/0x1a/0x2a/0x3a frames.
		@Volatile
		var accOffset: FloatArray? = null
		@Volatile
		var gyroOffset: FloatArray? = null
		@Volatile
		var magOffset: FloatArray? = null
		@Volatile
		var accMat: CalMatrix? = null
		@Volatile
		var gyroMat: CalMatrix? = null
		@Volatile
		var magMat: CalMatrix? = null
		@Volatile
		var magScale: Float? = null
		@Volatile
		var calibLegacyAhrs: Boolean? = null
		@Volatile
		var calibMagStrict: Int? = null
		@Volatile
		var calibRfPower: Int? = null
		// 0x09/0x19 status flags/merge readback + battery voltage (not the signed 13-bit freq sample).
		@Volatile
		var statusFlags: Int? = null
		@Volatile
		var mergeMode: Int? = null
		@Volatile
		var batteryVoltageV: Float? = null
		@Volatile
		var batteryRawMv: Int? = null
		@Volatile
		var hwByte: Int? = null
		@Volatile
		var tailMarker: Int? = null
		// 0xE9/0xF9 status details: i16 gyro triple, u32 counter, signed frequency-offset sample.
		@Volatile
		var statusGyro: IntArray? = null
		@Volatile
		var statusCounter: Long? = null
		@Volatile
		var uptimeSec: Long? = null
		@Volatile
		var freqOffset: Float? = null
		@Volatile
		var calib4AValid: Boolean = false
		var imuAcceptedSince4A: Int = 0
		// Receiver-observed RSSI (forwarded IMU body[3], native State+0x30).
		var receiverRssiEwma: Float = -80f
		@Volatile
		var receiverRssi: Int? = null
		// Shared status health fields: FlashError = flags&1, HardwareCheck = i8(body[30]),
		// RegisterCheck = body[31]==0x75.
		@Volatile
		var flashError: Boolean? = null
		@Volatile
		var hardwareCheck: Int? = null
		@Volatile
		var registerCheck: Boolean? = null
		// Rolling average of accepted IMU frame arrival intervals (ms); shown as
		// SlimeVR ping (there is no RTT field on Rebocap) and in diagnostics.
		var lastImuAt: Long = 0
		val frameIntervals = ArrayDeque<Float>()
		@Volatile
		var frameIntervalMs: Float? = null
	}

	/** Dongle receiver hardware/stats from class-D frames (0x0D/0x1D/0x2D/0x3D/0xED/0xFD). */
	private class ReceiverInfo {
		@Volatile
		var firmware: Int? = null
		@Volatile
		var hostCfg: Int = 0
		@Volatile
		var recordWord: String = ""
		@Volatile
		var rfVector: String = ""
		@Volatile
		var lastSeen: Long = 0
		val bankValidity = IntArray(3)
		val bankSlots = Array(3) { ByteArray(0) }
		val bankSeen = BooleanArray(3)
	}
	private val receiver = ReceiverInfo()

	/** Row-major 3x3 calibration matrices (pos = v>=0 rows, neg = v<0 rows). */
	private class CalMatrix(val pos: FloatArray, val neg: FloatArray)

	private fun u16(b: ByteArray, o: Int): Int =
		(b[o].toInt() and 0xFF) or ((b[o + 1].toInt() and 0xFF) shl 8)

	/** Sign-extend the low 11 bits (native `shl 5; sar 5` on the 16-bit status sample). */
	private fun signExtend11(raw: Int): Int {
		val v = raw and 0x7FF
		return if ((v and 0x400) != 0) v - 0x800 else v
	}

	private fun f32(b: ByteArray, o: Int): Float = Float.fromBits(
		(b[o].toInt() and 0xFF) or
			((b[o + 1].toInt() and 0xFF) shl 8) or
			((b[o + 2].toInt() and 0xFF) shl 16) or
			((b[o + 3].toInt() and 0xFF) shl 24),
	)

	private fun parseCalMatrix(frame: ByteArray): CalMatrix {
		// body[0x03..0x1a] = 12 u16 LE -> frame[5..28]
		val w = IntArray(12) { u16(frame, 5 + 2 * it) }
		fun diag(i: Int) = w[i] / 150000f + 0.85f
		fun off(i: Int) = w[i] / 150000f - 0.2f
		val pos = floatArrayOf(
			diag(0), off(1), off(2),
			off(3), diag(4), off(5),
			off(6), off(7), diag(8),
		)
		val neg = pos.copyOf()
		neg[0] = diag(9)
		neg[4] = diag(10)
		neg[8] = diag(11)
		return CalMatrix(pos, neg)
	}

	private fun parseOffsets0A(frame: ByteArray): FloatArray {
		// body[0x03..0x14] = 9 u16 mantissas, body[0x15..0x1d] = 9 i8 exponents.
		val out = FloatArray(9)
		for (i in 0..8) {
			val w = u16(frame, 5 + 2 * i)
			val s = frame[23 + i].toInt()
			val mag = (if (s < 0) -s else s) * 60000 - 60000 + w
			out[i] = (if (s < 0) -mag else mag) / 15000f
		}
		return out
	}

	/** Native calibration: v = raw - offset; out_i = (v_i > 0 ? pos : neg).row_i . v. */
	private fun applyCal(vec: FloatArray, offset: FloatArray, m: CalMatrix): FloatArray {
		val v = floatArrayOf(vec[0] - offset[0], vec[1] - offset[1], vec[2] - offset[2])
		val out = FloatArray(3)
		for (i in 0 until 3) {
			val mat = if (v[i] > 0f) m.pos else m.neg
			out[i] = mat[i * 3] * v[0] + mat[i * 3 + 1] * v[1] + mat[i * 3 + 2] * v[2]
		}
		return out
	}

	/** Process periodic class-2 calibration frames (0x0a offsets, 0x1a/0x2a/0x3a matrices). */
	private fun processCalibFrame(frame: ByteArray, node: Int) {
		val st = nodes.computeIfAbsent(node) { NodeState(it) }
		val sub = (frame[2].toInt() and 0xFF) ushr 4
		// 0x4A alternate compact offsets: XOR checksum gates the whole frame (incl. flags).
		if (sub == 4) {
			var c = 0xA5 xor (frame[4].toInt() and 0xFF)
			for (i in 5..31) c = c xor (frame[i].toInt() and 0xFF)
			if ((c and 0xFF) != (frame[32].toInt() and 0xFF)) return
		}
		val flags = frame[33].toInt() and 0xFF
		st.calibLegacyAhrs = (flags and 0x80) != 0
		val v = flags and 0x7F
		st.calibMagStrict = if (v <= 40) 41 - v else 39
		when (sub) {
			0 -> {
				// A valid 0x4A wins over the periodic 0x0A offset frame in native.
				if (!st.calib4AValid) {
					val o = parseOffsets0A(frame)
					st.accOffset = o.copyOfRange(0, 3)
					st.gyroOffset = o.copyOfRange(3, 6)
					st.magOffset = o.copyOfRange(6, 9)
				}
			}
			4 -> {
				val out = FloatArray(9)
				var ok = true
				for (i in 0..8) {
					val o = 5 + 3 * i
					val bits = ((frame[o].toInt() and 0xFF) shl 8) or
						((frame[o + 1].toInt() and 0xFF) shl 16) or
						((frame[o + 2].toInt() and 0xFF) shl 24)
					val fv = Float.fromBits(bits)
					if (!fv.isFinite() || kotlin.math.abs(fv) > 1_000_000f) {
						ok = false
						break
					}
					out[i] = fv
				}
				if (ok) {
					st.accOffset = out.copyOfRange(0, 3)
					st.gyroOffset = out.copyOfRange(3, 6)
					st.magOffset = out.copyOfRange(6, 9)
					st.calib4AValid = true
					st.imuAcceptedSince4A = 0
				}
			}
			1 -> st.accMat = parseCalMatrix(frame)
			2 -> {
				st.gyroMat = parseCalMatrix(frame)
				val p = f32(frame, 29)
				val e = p.toInt()
				st.calibRfPower = 28 - e.coerceIn(10, 27)
			}
			3 -> {
				st.magMat = parseCalMatrix(frame)
				val s = f32(frame, 29)
				if (s.isFinite() && s > 1e-4f && s < 10000f) st.magScale = s
			}
		}
	}

	/** Calibrated magnetometer field in gauss (native units) using tracker-reported calibration. */
	private fun calibratedMag(st: NodeState, raw: IntArray): FloatArray? {
		val off = st.magOffset ?: return null
		val mat = st.magMat ?: return null
		val c = applyCal(floatArrayOf(raw[0].toFloat(), raw[1].toFloat(), raw[2].toFloat()), off, mat)
		return floatArrayOf(c[0] * 0.0015f, c[1] * 0.0015f, c[2] * 0.0015f)
	}

	/** Mag calibration for anti-mag writes: SlimeVR-side calibration, else the tracker's own reported values. */
	private fun magCalFor(node: Int): Pair<FloatArray, Float>? {
		calibrator.magCal(node)?.let { return it }
		val st = nodes[node] ?: return null
		val off = st.magOffset ?: return null
		val scale = st.magScale ?: return null
		return Pair(off, scale)
	}

	private val nodes = ConcurrentHashMap<Int, NodeState>()
	private val rx = ByteArrayOutputStream()
	private var msgNum = 0
	private val calibrator = RebocapCalibrator()
	// Frames requested by HTTP endpoints (AHRS mode, anti-magnetic strength, ...),
	// written by the dongle reader thread to avoid concurrent USB writes.
	private val outbound = java.util.concurrent.ConcurrentLinkedQueue<ByteArray>()
	// The dongle has a single pending host-frame mailbox and drops/overwrites frames sent
	// back-to-back, so host frames are paced ~25 ms apart (also used for multi-node commands).
	private var lastOutboundAt = 0L
	// Suppress SlimeVR tap detection for a few seconds after a power/restart command: trackers
	// produce a large acceleration transient while rebooting, which otherwise looks like taps
	// (e.g. two on the chest tracker -> unintended yaw reset).
	@Volatile
	private var tapSuppressUntil = 0L

	// ---- Node-ID change state (0x23 normal variant + CRC-16 at body[30..31]; verified live on fw v19) ----
	private class NodeIdJob(val oldId: Int, val newId: Int, val chipId: ByteArray, val startMs: Long) {
		@Volatile
		var phase: Int = 0 // 0 = sending change frames, 1 = waiting for tracker confirmation, 2 = done
		@Volatile
		var sent: Int = 0
		@Volatile
		var lastMessage: String = ""
		@Volatile
		var finishAt: Long = 0L
		var nextSendAt: Long = 0L
	}
	private data class NodeIdResult(val oldId: Int, val newId: Int, val ok: Boolean, val message: String, val sweepX: Int)
	private val nodeIdLock = Any()
	private var nodeIdJob: NodeIdJob? = null
	private var nodeIdResult: NodeIdResult? = null
	// Chip ID -> original/default node ID, persisted in rebocap-ids.txt. First node ID
	// at which a chip is seen becomes its remembered default; node ID changes never
	// overwrite it, so trackers can be restored automatically later.
	private val defaultNodeByChip = ConcurrentHashMap<String, Int>()
	private var idsConfigLoaded = false
	// Queued node-ID moves (from -> to) for "restore default IDs" (handles swaps via temp IDs).
	private val restoreQueue = ArrayDeque<Pair<Int, Int>>()
	private var restoreActive = false
	private var restoreMessage = ""
	private var restoreNextAt = 0L

	/** Queue a node-ID change (old node active, new ID currently unused). Returns null or an error string. */
	private fun requestNodeIdChange(oldId: Int, newId: Int): String? {
		if (oldId !in 0..14 || newId !in 0..14) return "node and new must be 0..14"
		if (oldId == newId) return "new node ID is the same as the current one"
		val st = nodes[oldId]
		if (st == null || st.tracker == null) return "node $oldId is not active"
		val chip = st.chipPad?.copyOf() ?: return "chip id for node $oldId is not known yet"
		val used = nodes[newId]
		if (used != null && (used.chipPad != null || used.tracker != null)) return "node $newId is already in use"
		synchronized(nodeIdLock) {
			if (nodeIdJob != null) return "another node ID change is already in progress"
			nodeIdJob = NodeIdJob(oldId, newId, chip, System.currentTimeMillis())
			nodeIdResult = null
			val job = nodeIdJob!!
			job.lastMessage = "sending node ID change frame"
			job.nextSendAt = System.currentTimeMillis()
		}
		LogManager.info("[Rebocap] Node ID change requested: $oldId -> $newId")
		return null
	}

	private fun nodeIdStatusJson(): String {
		synchronized(nodeIdLock) {
			val job = nodeIdJob
			val res = nodeIdResult
			val sb = StringBuilder("{")
			sb.append("\"busy\":").append(job != null)
			if (job != null) {
				val phase = if (job.phase == 0) "sending ID change frame" else "waiting for tracker confirmation"
				sb.append(",\"oldId\":").append(job.oldId)
					.append(",\"newId\":").append(job.newId)
					.append(",\"sweepX\":0")
					.append(",\"phase\":\"$phase\"")
					.append(",\"message\":\"${job.lastMessage.replace("\"", "'")}\"")
			}
			sb.append(",\"restoring\":").append(restoreActive)
				.append(",\"remaining\":").append(restoreQueue.size)
				.append(",\"restoreMessage\":\"${restoreMessage.replace("\"", "'")}\"")
			sb.append(",\"result\":")
			if (res == null) {
				sb.append("null")
			} else {
				sb.append("{\"oldId\":${res.oldId},\"newId\":${res.newId},\"ok\":${res.ok},\"sweepX\":0,\"message\":\"${res.message.replace("\"", "'")}\"}")
			}
			sb.append("}")
			return sb.toString()
		}
	}

	/** Called from the dongle reader loop: advances the node-ID change state machine. */
	private fun processNodeIdJob(dongle: RebocapDongle, now: Long) {
		val job = synchronized(nodeIdLock) { nodeIdJob } ?: return
		if (job.phase == 2) return
		if (now < job.nextSendAt) return
		if (job.phase == 0) {
			// Send the single verified 0x23 frame a few times for reliability.
			dongle.write(RebocapMessages.nodeIdChange(job.oldId, job.newId))
			job.sent++
			if (job.sent >= 3) {
				job.phase = 1
				job.finishAt = now + 1500L
				job.lastMessage = "waiting for tracker confirmation"
			} else {
				job.nextSendAt = now + 70L
			}
		} else if (job.phase == 1) {
			if (now >= job.finishAt) finishNodeIdJob(job, false, 0)
		}
	}

	private fun finishNodeIdJob(job: NodeIdJob, ok: Boolean, sweepX: Int) {
		synchronized(nodeIdLock) {
			if (nodeIdJob !== job) return
			nodeIdJob = null
			job.phase = 2
			val msg = if (ok) {
				"node ID changed: ${job.oldId} -> ${job.newId}"
			} else {
				"no confirmation from node ${job.newId}; tracker ID unchanged (is the target powered on, and is the new ID free?)"
			}
			nodeIdResult = NodeIdResult(job.oldId, job.newId, ok, msg, 0)
			LogManager.info("[Rebocap] Node ID change ${if (ok) "confirmed" else "failed"}: $msg")
		}
		if (ok) {
			// Move the node state / tracker / LED config from oldId to newId.
			val oldSt = nodes.remove(job.oldId)
			if (oldSt != null) {
				oldSt.node = job.newId
				oldSt.chipPad = job.chipId.copyOf()
				oldSt.device?.let { dev ->
					dev.nodeNumber = job.newId
					dev.hardwareIdentifier = "rebocap:%02X".format(job.newId)
				}
				// Rename to the standard Rebocap name/body part for the new node ID.
				oldSt.tracker?.let { tr ->
					val label = POSITION_LABEL[job.newId] ?: "Node ${job.newId}"
					tr.displayName = "Rebocap $label"
					POSITION_BY_NODE[job.newId]?.let { tr.trackerPosition = it }
					LogManager.info("[Rebocap] Renamed node ${job.newId} tracker to '${tr.displayName}'")
				}
				nodes[job.newId] = oldSt
			}
			rgbByNode.remove(job.oldId)?.let { rgbByNode.putIfAbsent(job.newId, it) }
			rgbSent.remove(job.oldId)
			identifyUntil.remove(job.oldId)
			saveRgbConfig() // keep rebocap-rgb.txt in sync with the new node number
		}
		synchronized(nodeIdLock) {
			if (restoreActive) {
				if (ok) {
					restoreNextAt = System.currentTimeMillis() + 800L
					advanceRestore()
				} else {
					restoreActive = false
					restoreQueue.clear()
					restoreMessage = "restore failed: no confirmation for node ${job.oldId} -> ${job.newId}"
					LogManager.warning("[Rebocap] Restore default IDs failed: ${restoreMessage}")
				}
			}
		}
	}

	private fun chipHex(pad: ByteArray): String = pad.joinToString("") { "%02x".format(it.toInt() and 0xFF) }

	private fun idsConfigFile(): java.io.File? {
		val appData = System.getenv("APPDATA") ?: return null
		return java.io.File(appData, "dev.slimevr.SlimeVR\\rebocap-ids.txt")
	}

	private fun ensureIdsConfigLoaded() {
		if (idsConfigLoaded) return
		synchronized(nodeIdLock) {
			if (idsConfigLoaded) return
			idsConfigLoaded = true
			val file = idsConfigFile() ?: return
			if (!file.isFile) return
			try {
				file.readLines().forEach { line ->
					val parts = line.trim().split("=")
					if (parts.size == 2) {
						val chip = parts[0].trim().lowercase()
						val id = parts[1].trim().toIntOrNull()
						if (chip.length == 32 && id != null && id in 0..14) defaultNodeByChip[chip] = id
					}
				}
				if (defaultNodeByChip.isNotEmpty()) {
					LogManager.info("[Rebocap] Remembered ${defaultNodeByChip.size} tracker chip ID(s) from rebocap-ids.txt")
				}
			} catch (e: Exception) {
				LogManager.warning("[Rebocap] Failed to read rebocap-ids.txt: ${e.message}")
			}
		}
	}

	private fun saveIdsConfig() {
		val file = idsConfigFile() ?: return
		try {
			file.parentFile?.mkdirs()
			val text = defaultNodeByChip.entries.sortedBy { it.key }.joinToString("\n") { "${it.key}=${it.value}" }
			file.writeText(text + if (text.isEmpty()) "" else "\n")
		} catch (e: Exception) {
			LogManager.warning("[Rebocap] Could not save rebocap-ids.txt: ${e.message}")
		}
	}

	/** Remember the first node ID a chip is seen at (its original/default ID). */
	private fun rememberTrackerChip(node: Int, pad: ByteArray) {
		ensureIdsConfigLoaded()
		val hex = chipHex(pad)
		val prev = synchronized(nodeIdLock) { defaultNodeByChip.putIfAbsent(hex, node) }
		if (prev == null) {
			saveIdsConfig()
			LogManager.info("[Rebocap] Remembered tracker chip $hex default node $node")
		}
	}

	/** Plan a restore: targetNode=null restores all online trackers, else just that node. */
	private fun planRestore(targetNode: Int?): Pair<ArrayDeque<Pair<Int, Int>>, String?> {
		ensureIdsConfigLoaded()
		val active = nodes.entries.filter { it.value.tracker != null && it.value.chipPad != null }
		val chipOfNode = HashMap<Int, String>()
		val cur = HashMap<String, Int>()
		val def = HashMap<String, Int>()
		for ((n, st) in active) {
			val hex = chipHex(st.chipPad!!)
			chipOfNode[n] = hex
			cur[hex] = n
			synchronized(nodeIdLock) { defaultNodeByChip[hex] }?.let { def[hex] = it }
		}
		val plan = ArrayDeque<Pair<Int, Int>>()
		if (targetNode != null) {
			val hex = chipOfNode[targetNode] ?: return Pair(plan, "node $targetNode is not active")
			val d = def[hex] ?: return Pair(plan, "no remembered default ID for node $targetNode's chip")
			if (d == targetNode) return Pair(plan, null)
			if (active.any { it.key == d }) return Pair(plan, "default node $d is currently in use")
			plan.add(targetNode to d)
			return Pair(plan, null)
		}
		if (cur.isEmpty()) return Pair(plan, "no active trackers")
		val online = cur.keys.toSet()
		val failed = HashSet<String>()
		val temp = HashMap(cur)
		while (true) {
			val occ = HashMap<Int, String>()
			for ((chip, n) in temp) occ[n] = chip
			var moved = false
			for (chip in online.sortedBy { temp[it] ?: 99 }) {
				if (chip in failed) continue
				val target = def[chip] ?: continue
				val nodeNow = temp[chip] ?: continue
				if (nodeNow == target) continue
				val holder = occ[target]
				if (holder != null && holder != chip) continue
				plan.add(nodeNow to target)
				temp[chip] = target
				moved = true
				break
			}
			if (moved) continue
			val pending = online.filter { it !in failed && def[it] != null && temp[it] != def[it] }
			if (pending.isEmpty()) break
			var victim: String? = null
			var unresolvable = false
			for (chip in pending.sorted()) {
				val target = def[chip] ?: continue
				val holder = occ[target]
				if (holder == null || holder == chip) continue
				// If the holder is already at its own default or cannot move, we can't free target.
				if (temp[holder] == def[holder] || holder in failed) {
					failed.add(chip)
					unresolvable = true
					break
				}
				if (victim == null) victim = chip
			}
			if (unresolvable) continue
			val v = victim ?: break
			val occupiedTargets = def.values.toSet()
			val free = (0..14).firstOrNull { it !in occ && it !in occupiedTargets }
				?: (0..14).firstOrNull { it !in occ }
			if (free == null) break
			plan.add(temp[v]!! to free)
			temp[v] = free
		}
		return Pair(plan, null)
	}

	private fun advanceRestore() {
		var toStart: Pair<Int, Int>? = null
		var failedMsg: String? = null
		synchronized(nodeIdLock) {
			if (!restoreActive) return
			if (nodeIdJob != null) return
			// Give the tracker a short settle time after its previous ID change;
			// sending the next 0x23 immediately can be missed.
			if (System.currentTimeMillis() < restoreNextAt) return
			val next = restoreQueue.removeFirstOrNull()
			if (next == null) {
				restoreActive = false
				restoreMessage = "restore finished"
				LogManager.info("[Rebocap] Restore default IDs finished")
				return
			}
			toStart = next
			restoreMessage = "restoring ${next.first} -> ${next.second} (${restoreQueue.size + 1} move(s) left)"
		}
		val (from, to) = toStart ?: return
		val err = requestNodeIdChange(from, to)
		if (err != null) {
			synchronized(nodeIdLock) {
				restoreActive = false
				restoreQueue.clear()
				restoreMessage = "restore failed: $err"
			}
			failedMsg = err
		}
		if (failedMsg != null) LogManager.warning("[Rebocap] Restore default IDs failed: $failedMsg")
	}

	private fun startRestore(targetNode: Int?): String? {
		synchronized(nodeIdLock) {
			if (nodeIdJob != null || restoreActive) return "another node ID change is already in progress"
		}
		val (plan, err) = planRestore(targetNode)
		if (err != null) return err
		if (plan.isEmpty()) return "no node ID changes needed"
		synchronized(nodeIdLock) {
			restoreQueue.clear()
			restoreQueue.addAll(plan)
			restoreActive = true
			restoreNextAt = System.currentTimeMillis() + 500L
			restoreMessage = "restore queued (${plan.size} move(s))"
		}
		LogManager.info("[Rebocap] Restore default IDs plan: ${plan.joinToString(", ") { "${it.first}->${it.second}" }}")
		advanceRestore()
		return null
	}

	/** Called when a 0x09/0x19 chip-id frame arrives: detects the tracker under its new node ID. */
	private fun handleNodeIdFrame(node: Int, pad: ByteArray) {
		val job = synchronized(nodeIdLock) { nodeIdJob } ?: return
		// The tracker can switch IDs immediately after the first frame, while we are still
		// in phase 0 (sending the extra copies). Migrate on the first matching frame in any
		// active phase so a duplicate tracker is never created for the new ID.
		if (job.phase == 2) return
		if (node != job.newId || !pad.contentEquals(job.chipId)) return
		finishNodeIdJob(job, true, 0)
	}

	// Optional per-tracker LED colours, read from %APPDATA%/dev.slimevr.SlimeVR/rebocap-rgb.txt
	// (lines: <node>=<R>,<G>,<B>, e.g. "0=0,40,0").  Sent to the trackers with 0x41 set_rgb.
	private val rgbByNode = ConcurrentHashMap<Int, IntArray>()
	private val rgbSent = ConcurrentHashMap<Int, String>()
	private var lastRgbCheck = 0L
	private var lastRgbMtime = -1L
	// Identify mode: temporarily blink a node's LED red/blue (does not change the saved colour).
	private val identifyUntil = ConcurrentHashMap<Int, Long>()

	// Optional raw-frame dump for diagnostics: POST /rebocap/dump?seconds=15
	@Volatile
	private var dumpUntil = 0L
	private var dumpWriter: java.io.BufferedWriter? = null

	override fun run() {
		startHttpApi()
		var loggedMissing = false
		while (!isInterrupted) {
			val dongle = RebocapDongle()
			if (!dongle.open()) {
				if (!loggedMissing) {
					LogManager.info("[Rebocap] Dongle not found (VID_248A:PID_8002); will keep looking")
					loggedMissing = true
				}
				try {
					sleep(2000)
				} catch (e: InterruptedException) {
					break
				}
				continue
			}
			loggedMissing = false
			LogManager.info("[Rebocap] Dongle connected; starting tracker stream")
			rx.reset()
			rgbSent.clear()
			var lastWake = 0L
			try {
				lastWake = sendWake(dongle)
				while (!isInterrupted) {
					val now = System.currentTimeMillis()
					if (now - lastWake >= WAKE_INTERVAL_MS) {
						lastWake = sendWake(dongle)
					}
					// Do not blind-send 0x20 to silent nodes: it requires a 22-byte
					// device-bound activation credential we cannot produce, and halted
					// trackers (after 0x07 shutdown/restart) need a physical power-on.
					// The 0x27 dongle heartbeat above maintains the host-presence lease.
					if (now - lastRgbCheck >= 1500) {
						lastRgbCheck = now
						reloadRgbConfig()
					}
					val rgbNodes = HashSet<Int>(rgbByNode.keys)
					rgbNodes.addAll(identifyUntil.keys)
					for (node in rgbNodes) {
						val st = nodes[node]
						if (st == null || st.lastSeen <= 0) continue
						val until = identifyUntil[node] ?: 0L
						val identifying = until > now
						val color: IntArray?
						if (identifying) {
							// Fast red/blue alternation (~4 Hz) so the tracker is easy to spot.
							color = if (((now / 120L) and 1L) == 0L) intArrayOf(255, 0, 0) else intArrayOf(0, 0, 255)
						} else {
							if (until != 0L) identifyUntil.remove(node)
							color = rgbByNode[node]
						}
						if (color == null) continue
						val sig = "${color[0]},${color[1]},${color[2]}"
						if (rgbSent[node] != sig) {
							sendRgb(dongle, node, color, quiet = identifying)
							rgbSent[node] = sig
						}
					}
					// Calibration state machine (starts/ends tasks and emits host frames).
					for (fr in calibrator.tick(now)) outbound.add(fr)
					// Pace outbound host frames: at most one every 25 ms.
					if (now - lastOutboundAt >= 25L) {
						val fr = outbound.poll()
						if (fr != null) {
							try {
								dongle.write(fr)
								lastOutboundAt = now
							} catch (e: IOException) {
								LogManager.warning("[Rebocap] Failed to write command frame: ${e.message}")
							}
						}
					}
					try {
						processNodeIdJob(dongle, now)
						advanceRestore()
					} catch (e: IOException) {
						LogManager.warning("[Rebocap] Failed to write node-ID frame: ${e.message}")
					}
					val chunk = dongle.read(50)
					if (chunk != null) {
						for (frame in extractFrames(chunk)) {
							recordDump(frame, now)
							processFrame(frame, now)
						}
					}
				}
			} catch (e: IOException) {
				LogManager.info("[Rebocap] Dongle disconnected or read failed: ${e.message}")
			} catch (e: Throwable) {
				LogManager.severe("[Rebocap] Unexpected error: ${e.message}", e)
			} finally {
				dongle.close()
			}
			try {
				sleep(1500)
			} catch (e: InterruptedException) {
				break
			}
		}
	}

	private fun sendWake(dongle: RebocapDongle): Long {
		// 0x27 to the dongle itself (target 0xC8, work bit clear). body[12..15] is a
		// u32 LE host-presence delay of 180 s (payload bytes 00 00 b4 00 at body[10..13]).
		val payload = byteArrayOf(0, 0, 0xB4.toByte(), 0)
		dongle.write(hostFrame(0x27, 0xC8, nextMsg(), payload, workBit = false))
		return System.currentTimeMillis()
	}

	@Synchronized
	private fun nextMsg(): Int {
		msgNum = (msgNum + 1) and 0x7FFF
		return msgNum
	}

	/**
	 * Tiny local HTTP control API used by the SlimeVR GUI's tracker settings page:
	 *   GET  /rebocap/rgb                 -> {"0":[r,g,b], ...}
	 *   POST /rebocap/rgb?node=N&r=R&g=G&b=B  -> sets that tracker's LED colour
	 * Bound to 127.0.0.1 only.
	 */
	private fun startHttpApi() {
		try {
			val server = com.sun.net.httpserver.HttpServer.create(java.net.InetSocketAddress("127.0.0.1", 21111), 0)
			server.createContext("/rebocap/rgb") { ex ->
				try {
					ex.responseHeaders.add("Access-Control-Allow-Origin", "*")
					ex.responseHeaders.add("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
					ex.responseHeaders.add("Access-Control-Allow-Headers", "*")
					ex.responseHeaders.add("Content-Type", "application/json")
					val method = ex.requestMethod.uppercase()
					var body = ""
					var status = 200
					if (method == "OPTIONS") {
						status = 204
					} else if (method == "GET") {
						body = rgbByNode.entries.sortedBy { it.key }
							.joinToString(",", "{", "}") { (n, c) -> "\"$n\":[${c[0]},${c[1]},${c[2]}]" }
					} else if (method == "POST") {
						val q = parseQuery(ex.requestURI.rawQuery)
						val node = q["node"]?.toIntOrNull()
						val r = q["r"]?.toIntOrNull()
						val g = q["g"]?.toIntOrNull()
						val b = q["b"]?.toIntOrNull()
						if (node == null || node !in 0..14 || r == null || g == null || b == null ||
							r !in 0..255 || g !in 0..255 || b !in 0..255
						) {
							status = 400
							body = "{\"ok\":false,\"error\":\"bad parameters\"}"
						} else {
							rgbByNode[node] = intArrayOf(r, g, b)
							saveRgbConfig()
							body = "{\"ok\":true}"
						}
					} else {
						status = 405
						body = "{\"ok\":false}"
					}
					val bytes = body.toByteArray(Charsets.UTF_8)
					ex.sendResponseHeaders(status, if (status == 204) -1 else bytes.size.toLong())
					if (status != 204) ex.responseBody.use { it.write(bytes) }
				} catch (e: Exception) {
					LogManager.warning("[Rebocap] HTTP API error: ${e.message}")
				} finally {
					ex.close()
				}
			}
			server.createContext("/rebocap/dump") { ex ->
				try {
					ex.responseHeaders.add("Access-Control-Allow-Origin", "*")
					ex.responseHeaders.add("Content-Type", "application/json")
					var body = "{\"ok\":false}"
					if (ex.requestMethod.equals("POST", true)) {
						val q = parseQuery(ex.requestURI.rawQuery)
						val seconds = (q["seconds"]?.toIntOrNull() ?: 15).coerceIn(1, 120)
						val file = java.io.File(System.getProperty("java.io.tmpdir"), "rebocap_dump.txt")
						dumpWriter?.let {
							try {
								it.close()
							} catch (_: Exception) {
							}
						}
						dumpWriter = java.io.BufferedWriter(java.io.FileWriter(file, false))
						dumpUntil = System.currentTimeMillis() + seconds * 1000L
						LogManager.info("[Rebocap] Dumping raw frames for ${seconds}s to ${file.absolutePath}")
						val escapedPath = file.absolutePath.replace("\\", "\\\\")
						body = "{\"ok\":true,\"seconds\":$seconds,\"path\":\"$escapedPath\"}"
					}
					val bytes = body.toByteArray(Charsets.UTF_8)
					ex.sendResponseHeaders(200, bytes.size.toLong())
					ex.responseBody.use { it.write(bytes) }
				} catch (e: Exception) {
					LogManager.warning("[Rebocap] Dump API error: ${e.message}")
				} finally {
					ex.close()
				}
			}
			server.createContext("/rebocap/status") { ex ->
				try {
					ex.responseHeaders.add("Access-Control-Allow-Origin", "*")
					ex.responseHeaders.add("Content-Type", "application/json")
					val sb = StringBuilder("{")
					// Magnetometer quality colours like the Rebocap app: compare each node's
					// field magnitude with the average of all active nodes in the session.
					// (green within 10%, yellow within 25%, red beyond 25% deviation).
					val magByNode = HashMap<Int, Double>()
					for ((n, st) in nodes) {
						val m = st.magUT ?: continue
						if (st.tracker?.status != TrackerStatus.OK) continue
						magByNode[n] = kotlin.math.sqrt(
							(m[0] * m[0] + m[1] * m[1] + m[2] * m[2]).toDouble(),
						)
					}
					val avgMag = if (magByNode.isEmpty()) 0.0 else magByNode.values.average()
					fun appendFloats(key: String, arr: FloatArray) {
						sb.append("\"$key\":[")
						for (i in arr.indices) {
							if (i > 0) sb.append(",")
							sb.append(fmt("%.5f", arr[i].toDouble()))
						}
						sb.append("],")
					}
					fun diag3(m: FloatArray) = floatArrayOf(m[0], m[4], m[8])
					var first = true
					for ((n, st) in nodes.entries.sortedBy { it.key }) {
						val tr = st.tracker ?: continue
						if (!first) sb.append(",")
						first = false
						sb.append("\"$n\":{")
						val m = st.magUT
						if (m != null) {
							val mag = kotlin.math.sqrt(
								(m[0] * m[0] + m[1] * m[1] + m[2] * m[2]).toDouble(),
							)
							sb.append("\"magUT\":[")
								.append(fmt("%.2f", m[0])).append(",")
								.append(fmt("%.2f", m[1])).append(",")
								.append(fmt("%.2f", m[2])).append("],")
							sb.append("\"magMagnitudeUT\":").append(fmt("%.2f", mag)).append(",")
							if (avgMag > 0.0) {
								val dev = kotlin.math.abs(mag - avgMag) / avgMag
								val level = when {
									dev <= 0.10 -> "green"
									dev <= 0.25 -> "yellow"
									else -> "red"
								}
								sb.append("\"magLevel\":\"$level\",")
								sb.append("\"magAverageUT\":").append(fmt("%.2f", avgMag)).append(",")
							}
						}
						// Tracker-reported calibration (0x0a / 0x1a / 0x2a / 0x3a).
						st.accOffset?.let { appendFloats("accOffset", it) }
						st.gyroOffset?.let { appendFloats("gyroOffset", it) }
						st.magOffset?.let { appendFloats("magOffset", it) }
						st.magScale?.let { sb.append("\"magScale\":").append(fmt("%.5f", it.toDouble())).append(",") }
						st.accMat?.let { appendFloats("accTransPos", it.pos); appendFloats("accTransNegDiag", diag3(it.neg)) }
						st.gyroMat?.let { appendFloats("gyroTransPos", it.pos); appendFloats("gyroTransNegDiag", diag3(it.neg)) }
						st.magMat?.let { appendFloats("magTransPos", it.pos); appendFloats("magTransNegDiag", diag3(it.neg)) }
						st.calibLegacyAhrs?.let { sb.append("\"calibLegacyAhrs\":").append(it).append(",") }
						st.calibMagStrict?.let { sb.append("\"calibMagStrict\":").append(it).append(",") }
						st.calibRfPower?.let { sb.append("\"calibRfPower\":").append(it).append(",") }
						st.batteryPct?.let { sb.append("\"batteryPct\":").append(fmt("%.1f", it)).append(",") }
						st.batteryVoltageV?.let { sb.append("\"batteryVoltageV\":").append(fmt("%.3f", it.toDouble())).append(",") }
						st.batteryRawMv?.let { sb.append("\"batteryRawMv\":").append(it).append(",") }
						st.mergeMode?.let { sb.append("\"mergeStatus\":").append(it).append(",") }
						st.statusFlags?.let { sb.append("\"statusFlags\":").append(it).append(",") }
						st.freqOffset?.let { sb.append("\"freqOffset\":").append(fmt("%.2f", it.toDouble())).append(",") }
						st.statusCounter?.let { sb.append("\"statusCounter\":").append(it).append(",") }
						st.uptimeSec?.let { sb.append("\"uptimeSec\":").append(it).append(",") }
						st.statusGyro?.let { g -> sb.append("\"statusGyro\":[${g[0]},${g[1]},${g[2]}],") }
						st.frameIntervalMs?.let { sb.append("\"frameIntervalMs\":").append(fmt("%.2f", it.toDouble())).append(",") }
						st.flashError?.let { sb.append("\"flashError\":").append(it).append(",") }
						st.hardwareCheck?.let { sb.append("\"hardwareCheck\":").append(it).append(",") }
						st.registerCheck?.let { sb.append("\"registerCheck\":").append(it).append(",") }
						st.hwByte?.let { sb.append("\"hwByte\":").append(it).append(",") }
						st.tailMarker?.let { sb.append("\"tailMarker\":").append(it).append(",") }
						st.rssi?.let { sb.append("\"rssiDbm\":").append(it).append(",") }
						st.receiverRssi?.let { sb.append("\"receiverRssiDbm\":").append(it).append(",") }
						st.fw?.let { sb.append("\"firmware\":").append(it).append(",") }
						st.chipPad?.let { pad ->
							val hex = chipHex(pad)
							sb.append("\"chipId\":\"").append(hex).append("\",")
							synchronized(nodeIdLock) { defaultNodeByChip[hex] }?.let {
								sb.append("\"defaultId\":").append(it).append(",")
							}
						}
						st.outQuat?.let { q ->
							sb.append("\"quat\":[")
								.append(fmt("%.4f", q.w)).append(",")
								.append(fmt("%.4f", q.x)).append(",")
								.append(fmt("%.4f", q.y)).append(",")
								.append(fmt("%.4f", q.z)).append("],")
						}
						st.gyroRaw?.let { g ->
							sb.append("\"gyroRaw\":[${g[0]},${g[1]},${g[2]}],")
						}
						st.rawMag?.let { r ->
							sb.append("\"magRaw\":[${r[0]},${r[1]},${r[2]}],")
						}
						st.reportedRgb?.let { c ->
							sb.append("\"rgbReported\":[${c[0]},${c[1]},${c[2]}],")
						}
						sb.append("\"accelTotalG\":").append(fmt("%.3f", st.accelTotalG)).append(",")
						sb.append("\"linAccelG\":").append(fmt("%.3f", st.linAccelG)).append(",")
						sb.append("\"peakAccelG\":").append(fmt("%.3f", st.peakAccelG)).append(",")
						sb.append("\"frames\":").append(st.frameCount).append(",")
						sb.append("\"lastSeenMs\":").append(if (st.lastSeen > 0) System.currentTimeMillis() - st.lastSeen else -1L).append(",")
						sb.append("\"connected\":").append(tr.status == TrackerStatus.OK)
						sb.append("}")
					}
					sb.append("}")
					val bytes = sb.toString().toByteArray(Charsets.UTF_8)
					ex.sendResponseHeaders(200, bytes.size.toLong())
					ex.responseBody.use { it.write(bytes) }
				} catch (e: Exception) {
					LogManager.warning("[Rebocap] Status API error: ${e.message}")
				} finally {
					ex.close()
				}
			}
			server.createContext("/rebocap/receiver") { ex ->
				try {
					ex.responseHeaders.add("Access-Control-Allow-Origin", "*")
					ex.responseHeaders.add("Content-Type", "application/json")
					val bytes = receiverJson().toByteArray(Charsets.UTF_8)
					ex.sendResponseHeaders(200, bytes.size.toLong())
					ex.responseBody.use { it.write(bytes) }
				} catch (e: Exception) {
					LogManager.warning("[Rebocap] Receiver API error: ${e.message}")
				} finally {
					ex.close()
				}
			}
			// RF communication channel (default / channel 1), using the app's 0x13
			// MsgSyncFreqNodeId frames: broadcast to trackers first, then dongle-local update.
			server.createContext("/rebocap/channel") { ex ->
				try {
					ex.responseHeaders.add("Access-Control-Allow-Origin", "*")
					ex.responseHeaders.add("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
					ex.responseHeaders.add("Access-Control-Allow-Headers", "*")
					ex.responseHeaders.add("Content-Type", "application/json")
					val channels = arrayOf(
						Triple(0, "Default channel", RebocapMessages.CHANNEL_DEFAULT),
						Triple(1, "Channel 1", RebocapMessages.CHANNEL_1),
					)
					val currentVec = receiver.rfVector
					val currentIdx = if (currentVec.length == 8) {
						channels.indexOfFirst { ch -> ch.third.joinToString("") { "%02x".format(it) } == currentVec }
					} else -1
					var body = "{\"ok\":false}"
					var status = 200
					if (ex.requestMethod.equals("OPTIONS", true)) {
						status = 204
					} else if (ex.requestMethod.equals("GET", true)) {
						val sb = StringBuilder("{")
						sb.append("\"channel\":").append(currentIdx)
						sb.append(",\"name\":\"").append(if (currentIdx >= 0) channels[currentIdx].second else "Unknown").append("\"")
						sb.append(",\"rfVector\":\"").append(currentVec).append("\"")
						sb.append(",\"channels\":[")
						sb.append(channels.joinToString(",") { ch ->
							"{\"index\":${ch.first},\"name\":\"${ch.second}\",\"rfVector\":\"${ch.third.joinToString("") { "%02x".format(it) }}\"}"
						})
						sb.append("]}")
						body = sb.toString()
					} else if (ex.requestMethod.equals("POST", true)) {
						val q = parseQuery(ex.requestURI.rawQuery)
						val idx = q["value"]?.toIntOrNull() ?: q["channel"]?.let { v ->
							when (v.lowercase()) { "default", "0" -> 0; "1", "channel1", "channel 1" -> 1; else -> null }
						}
						if (idx == null || idx !in channels.indices) {
							status = 400
							body = "{\"ok\":false,\"error\":\"value must be 0 (default) or 1 (channel 1)\"}"
						} else {
							val freq = channels[idx].third
							// Trackers first, while the dongle is still on the old channel; then dongle local.
							outbound.add(RebocapMessages.channelChange(0xFF, nextMsg(), freq))
							outbound.add(RebocapMessages.channelChange(0xC8, nextMsg(), freq))
							LogManager.info("[Rebocap] RF channel change requested: ${channels[idx].second} (${freq.joinToString(",")})")
							body = "{\"ok\":true,\"channel\":$idx,\"name\":\"${channels[idx].second}\",\"rfVector\":\"${freq.joinToString("") { "%02x".format(it) }}\"}"
						}
					} else {
						status = 405
					}
					val bytes = body.toByteArray(Charsets.UTF_8)
					ex.sendResponseHeaders(status, if (status == 204) -1 else bytes.size.toLong())
					if (status != 204) ex.responseBody.use { it.write(bytes) }
				} catch (e: Exception) {
					LogManager.warning("[Rebocap] Channel API error: ${e.message}")
				} finally {
					ex.close()
				}
			}
			server.createContext("/rebocap/calibration") { ex ->
				try {
					ex.responseHeaders.add("Access-Control-Allow-Origin", "*")
					ex.responseHeaders.add("Content-Type", "application/json")
					val bytes = calibrator.statusJson().toByteArray(Charsets.UTF_8)
					ex.sendResponseHeaders(200, bytes.size.toLong())
					ex.responseBody.use { it.write(bytes) }
				} catch (e: Exception) {
					LogManager.warning("[Rebocap] Calibration status API error: ${e.message}")
				} finally {
					ex.close()
				}
			}
			server.createContext("/rebocap/calibrate") { ex ->
				try {
					ex.responseHeaders.add("Access-Control-Allow-Origin", "*")
					ex.responseHeaders.add("Access-Control-Allow-Methods", "POST, OPTIONS")
					ex.responseHeaders.add("Access-Control-Allow-Headers", "*")
					ex.responseHeaders.add("Content-Type", "application/json")
					var body = "{\"ok\":false}"
					var status = 200
					if (ex.requestMethod.equals("OPTIONS", true)) {
						status = 204
					} else if (ex.requestMethod.equals("POST", true)) {
						val q = parseQuery(ex.requestURI.rawQuery)
						val type = q["type"] ?: "gyro"
						val node = q["node"]?.toIntOrNull() ?: -1
						val defaultSecs = if (type.equals("mag", true)) 20 else 5
						val seconds = q["seconds"]?.toIntOrNull() ?: defaultSecs
						val err = calibrator.request(type, node, seconds)
						if (err == null) {
							body = "{\"ok\":true}"
						} else {
							status = 400
							body = "{\"ok\":false,\"error\":\"${err.replace("\"", "'")}\"}"
						}
					} else {
						status = 405
					}
					val bytes = body.toByteArray(Charsets.UTF_8)
					ex.sendResponseHeaders(status, if (status == 204) -1 else bytes.size.toLong())
					if (status != 204) ex.responseBody.use { it.write(bytes) }
				} catch (e: Exception) {
					LogManager.warning("[Rebocap] Calibrate API error: ${e.message}")
				} finally {
					ex.close()
				}
			}
			// AHRS mode / anti-magnetic controls.
			//   POST /rebocap/ahrs?node=N&mode=0..4   (merge mode: 0 9-axis, 1 6-axis, 2 3-axis, 3 6-axis new, 4 9-axis new)
			//   POST /rebocap/ahrs?node=N&legacy=0|1  (use_legacy_ahrs selector: 0 or 10 on the wire)
			//   POST /rebocap/antimag?node=N&value=1..40 (anti-magnetic strength; resends MAG_OFFSET with
			//        the node's current mag calibration and mag_reject = 41 - value, like the app)
			server.createContext("/rebocap/ahrs") { ex ->
				try {
					ex.responseHeaders.add("Access-Control-Allow-Origin", "*")
					ex.responseHeaders.add("Access-Control-Allow-Methods", "POST, OPTIONS")
					ex.responseHeaders.add("Content-Type", "application/json")
					var body = "{\"ok\":false}"
					var status = 200
					if (ex.requestMethod.equals("OPTIONS", true)) {
						status = 204
					} else if (ex.requestMethod.equals("POST", true)) {
						val q = parseQuery(ex.requestURI.rawQuery)
						val nodeParam = q["node"]?.toIntOrNull()
						val mode = q["mode"]?.toIntOrNull()
						val legacy = q["legacy"]?.let { it == "1" || it.equals("true", true) }
						if (nodeParam == null || (nodeParam != -1 && nodeParam !in 0..14) || (mode == null && legacy == null)) {
							status = 400
							body = "{\"ok\":false,\"error\":\"need node 0..14 or -1 and mode 0..4 or legacy 0|1\"}"
						} else if (mode != null && mode !in 0..4) {
							status = 400
							body = "{\"ok\":false,\"error\":\"mode must be 0..4\"}"
						} else {
							val targets = if (nodeParam == -1) nodes.keys.filter { it in 0..14 }.sorted() else listOf(nodeParam)
							for (node in targets) {
								if (mode != null) {
									outbound.add(
										RebocapMessages.syncData(
											RebocapMessages.CMD_MERGE_MODE, node, nextMsg(),
											floatArrayOf(0f, 0f, 0f), 1.0f, mode, 0,
										),
									)
									LogManager.info("[Rebocap] Node $node AHRS merge mode -> $mode")
								}
								if (legacy != null) {
									outbound.add(RebocapMessages.syncAhrsMode(node, nextMsg(), if (legacy) 10 else 0))
									LogManager.info("[Rebocap] Node $node use_legacy_ahrs -> $legacy")
								}
							}
							body = "{\"ok\":true,\"nodes\":${targets.joinToString(",", "[", "]")}}"
						}
					} else {
						status = 405
					}
					val bytes = body.toByteArray(Charsets.UTF_8)
					ex.sendResponseHeaders(status, if (status == 204) -1 else bytes.size.toLong())
					if (status != 204) ex.responseBody.use { it.write(bytes) }
				} catch (e: Exception) {
					LogManager.warning("[Rebocap] AHRS API error: ${e.message}")
				} finally {
					ex.close()
				}
			}
			server.createContext("/rebocap/antimag") { ex ->
				try {
					ex.responseHeaders.add("Access-Control-Allow-Origin", "*")
					ex.responseHeaders.add("Access-Control-Allow-Methods", "POST, OPTIONS")
					ex.responseHeaders.add("Content-Type", "application/json")
					var body = "{\"ok\":false}"
					var status = 200
					if (ex.requestMethod.equals("OPTIONS", true)) {
						status = 204
					} else if (ex.requestMethod.equals("POST", true)) {
						val q = parseQuery(ex.requestURI.rawQuery)
						val nodeParam = q["node"]?.toIntOrNull()
						val value = q["value"]?.toIntOrNull()
						if (nodeParam == null || (nodeParam != -1 && nodeParam !in 0..14) || value == null || value !in 1..40) {
							status = 400
							body = "{\"ok\":false,\"error\":\"need node 0..14 or -1 and value 1..40\"}"
						} else {
							val targets = if (nodeParam == -1) nodes.keys.filter { it in 0..14 && nodes[it]?.tracker != null }.sorted() else listOf(nodeParam)
							val missing = targets.filter { magCalFor(it) == null }
							if (targets.isEmpty()) {
								status = 400
								body = "{\"ok\":false,\"error\":\"no active trackers\"}"
							} else if (missing.isNotEmpty()) {
								status = 409
								body = "{\"ok\":false,\"error\":\"no magnetometer calibration known for node(s) ${missing.joinToString(", ")}; wait for the tracker's calibration frames or run magnetometer calibration first\"}"
							} else {
								for (node in targets) {
									val cal = magCalFor(node) ?: continue
									// Same frame as the app: MAG_OFFSET with current offsets/scale and mag_reject = 41 - value.
									outbound.add(
										RebocapMessages.syncData(
											RebocapMessages.CMD_MAG_OFFSET, node, nextMsg(),
											f3 = cal.first, scale = cal.second, mergeMode = 0, magReject = 41 - value,
										),
									)
									LogManager.info("[Rebocap] Node $node anti-magnetic value -> $value (wire ${41 - value})")
								}
								body = "{\"ok\":true,\"wireValue\":${41 - value},\"nodes\":${targets.joinToString(",", "[", "]")}}"
							}
						}
					} else {
						status = 405
					}
					val bytes = body.toByteArray(Charsets.UTF_8)
					ex.sendResponseHeaders(status, if (status == 204) -1 else bytes.size.toLong())
					if (status != 204) ex.responseBody.use { it.write(bytes) }
				} catch (e: Exception) {
					LogManager.warning("[Rebocap] Anti-mag API error: ${e.message}")
				} finally {
					ex.close()
				}
			}
			// RF transmit power (MsgSyncRFPower cmd 9 / 0x91, byte at body[23]).
			// The app's ReadUtil.send_update_rf_power(showPower) maps showPower 0..18 to
			// wire value 28 - showPower (device default wire 18 = showPower 10).
			server.createContext("/rebocap/rfpower") { ex ->
				try {
					ex.responseHeaders.add("Access-Control-Allow-Origin", "*")
					ex.responseHeaders.add("Access-Control-Allow-Methods", "POST, OPTIONS")
					ex.responseHeaders.add("Content-Type", "application/json")
					var body = "{\"ok\":false}"
					var status = 200
					if (ex.requestMethod.equals("OPTIONS", true)) {
						status = 204
					} else if (ex.requestMethod.equals("POST", true)) {
						val q = parseQuery(ex.requestURI.rawQuery)
						val nodeParam = q["node"]?.toIntOrNull()
						val value = q["value"]?.toIntOrNull()
						if (nodeParam == null || (nodeParam != -1 && nodeParam !in 0..14) || value == null || value !in 0..18) {
							status = 400
							body = "{\"ok\":false,\"error\":\"need node 0..14 or -1 and value 0..18\"}"
						} else {
							val targets = if (nodeParam == -1) nodes.keys.filter { it in 0..14 }.sorted() else listOf(nodeParam)
							val wire = 28 - value
							for (node in targets) outbound.add(RebocapMessages.rfPower(node, nextMsg(), wire))
							LogManager.info("[Rebocap] RF power -> $value (wire $wire) for nodes $targets")
							body = "{\"ok\":true,\"wireValue\":$wire,\"nodes\":${targets.joinToString(",", "[", "]")}}"
						}
					} else {
						status = 405
					}
					val bytes = body.toByteArray(Charsets.UTF_8)
					ex.sendResponseHeaders(status, if (status == 204) -1 else bytes.size.toLong())
					if (status != 204) ex.responseBody.use { it.write(bytes) }
				} catch (e: Exception) {
					LogManager.warning("[Rebocap] RF power API error: ${e.message}")
				} finally {
					ex.close()
				}
			}
			// Tracker power / sleep controls:
			//   POST /rebocap/power?node=N|-1&action=off|restart|wake|activate
			//   off      = MsgSyncShutDown (0x07, body[11]=0, sec=0) — full power-off; trackers
			//              generally need a physical button press to come back on.
			//   restart  = MsgSyncShutDown restart variant (0x07, body[11]=0x23)
			//   activate = 0x20 activate_node (zero payload) for the target node(s)
			//   wake     = immediate 0x27 host-presence heartbeat to the dongle (target 0xC8)
			//              and optional per-node telemetry confirmation via GET /rebocap/status
			//   activate = unavailable: 0x20 needs a device-bound 22-byte credential; zero
			//              payloads do not authenticate. Use wake or a physical power-on.
			server.createContext("/rebocap/power") { ex ->
				try {
					ex.responseHeaders.add("Access-Control-Allow-Origin", "*")
					ex.responseHeaders.add("Access-Control-Allow-Methods", "POST, OPTIONS")
					ex.responseHeaders.add("Content-Type", "application/json")
					var body = "{\"ok\":false}"
					var status = 200
					if (ex.requestMethod.equals("OPTIONS", true)) {
						status = 204
					} else if (ex.requestMethod.equals("POST", true)) {
						val q = parseQuery(ex.requestURI.rawQuery)
						val nodeParam = q["node"]?.toIntOrNull()
						val action = q["action"]?.lowercase() ?: ""
						if (nodeParam == null || (nodeParam != -1 && nodeParam !in 0..14)) {
							status = 400
							body = "{\"ok\":false,\"error\":\"need node 0..14 or -1\"}"
						} else if (action !in listOf("off", "restart", "wake", "activate")) {
							status = 400
							body = "{\"ok\":false,\"error\":\"action must be off, restart, wake or activate\"}"
						} else if (action == "activate") {
							// 0x20 activation is a device-bound credential handshake. No supported
							// credential producer exists on the host side; zero bytes are not accepted.
							status = 409
							body = "{\"ok\":false,\"error\":\"activate (0x20) is unavailable: its 22-byte payload is a device-bound credential; use wake (0x27 heartbeat) or a physical power-on\"}"
						} else {
							// Mute tap detection around power/restart commands so reboot acceleration
							// transients don't fire SlimeVR tap gestures (e.g. unintended yaw reset).
							tapSuppressUntil = System.currentTimeMillis() + 5000L
							for (st in nodes.values) st.tracker?.tapAccelGain = 0f
							val targets = if (nodeParam == -1) nodes.keys.filter { it in 0..14 }.sorted() else listOf(nodeParam)
							if (action == "wake") {
								// Dongle-local host-presence heartbeat: same 0x27 frame as the app
								// (target 0xC8, body[12..15]=180 s). It does not cross RF and cannot
								// revive a halted tracker; check for fresh 0x18 frames afterwards.
								outbound.add(RebocapMessages.shutdown(0xC8, nextMsg(), restart = false, shutdownSec = 180, pkgType = 7, cmd = 2))
								LogManager.info("[Rebocap] Wake heartbeat queued for nodes $targets")
								body = "{\"ok\":true,\"action\":\"wake\",\"heartbeat\":\"queued\",\"nodes\":${targets.joinToString(",", "[", "]")},\"note\":\"0x27 dongle heartbeat queued; trackers halted by power off/restart need a physical power-on\"}"
							} else {
								for (node in targets) {
									when (action) {
										"off" -> outbound.add(RebocapMessages.shutdown(node, nextMsg(), restart = false, shutdownSec = 0))
										"restart" -> outbound.add(RebocapMessages.shutdown(node, nextMsg(), restart = true, shutdownSec = 0))
									}
								}
								LogManager.info("[Rebocap] Power action '$action' for nodes $targets")
								body = "{\"ok\":true,\"action\":\"$action\",\"nodes\":${targets.joinToString(",", "[", "]")}}"
							}
						}
					} else {
						status = 405
					}
					val bytes = body.toByteArray(Charsets.UTF_8)
					ex.sendResponseHeaders(status, if (status == 204) -1 else bytes.size.toLong())
					if (status != 204) ex.responseBody.use { it.write(bytes) }
				} catch (e: Exception) {
					LogManager.warning("[Rebocap] Power API error: ${e.message}")
				} finally {
					ex.close()
				}
			}
			// Orientation reset (MsgSyncOrientation, pkg 7 cmd 0, body[11]=0x24).
			// Re-seeds the tracker's full orientation from its current accel + mag vectors.
			// acc_norm = 1.0; mag_norm = 1/|calibrated mag| (gauss), fallback 2.0; never 0/negative.
			// Verified live: node 0/1/2/3/4/7 reset in one frame; RAM-only, not persisted.
			server.createContext("/rebocap/orientation") { ex ->
				try {
					ex.responseHeaders.add("Access-Control-Allow-Origin", "*")
					ex.responseHeaders.add("Access-Control-Allow-Methods", "POST, OPTIONS")
					ex.responseHeaders.add("Content-Type", "application/json")
					var body = "{\"ok\":false}"
					var status = 200
					if (ex.requestMethod.equals("OPTIONS", true)) {
						status = 204
					} else if (ex.requestMethod.equals("POST", true)) {
						val q = parseQuery(ex.requestURI.rawQuery)
						val nodeParam = q["node"]?.toIntOrNull() ?: -1
						if (nodeParam != -1 && nodeParam !in 0..14) {
							status = 400
							body = "{\"ok\":false,\"error\":\"need node 0..14 or -1\"}"
						} else {
							val targets = if (nodeParam == -1) {
								nodes.entries.filter { it.key in 0..14 && it.value.tracker != null }.map { it.key }.sorted()
							} else {
								listOf(nodeParam).filter { nodes[it]?.tracker != null }
							}
							if (targets.isEmpty()) {
								status = 400
								body = "{\"ok\":false,\"error\":\"no active trackers\"}"
							} else {
								val vals = ArrayList<String>()
								for (node in targets) {
									val st = nodes[node]
									val mag = st?.rawMag?.let { calibratedMag(st, it) }?.let {
										kotlin.math.sqrt((it[0] * it[0] + it[1] * it[1] + it[2] * it[2]).toDouble())
									} ?: st?.magUT?.let {
										kotlin.math.sqrt((it[0] * it[0] + it[1] * it[1] + it[2] * it[2]).toDouble()) / 100.0
									} ?: 0.0
									var magNorm = if (mag > 1e-6) 1.0 / mag else 2.0
									if (!magNorm.isFinite() || magNorm <= 0.0) magNorm = 2.0
									magNorm = magNorm.coerceIn(0.1, 20.0)
									outbound.add(
										RebocapMessages.syncOrientation(node, nextMsg(), 1.0f, magNorm.toFloat()),
									)
									vals.add("\"$node\":${fmt("%.4f", magNorm)}")
									LogManager.info("[Rebocap] Orientation reset for node $node (acc_norm=1.0, mag_norm=${fmt("%.4f", magNorm)})")
								}
								tapSuppressUntil = maxOf(tapSuppressUntil, System.currentTimeMillis() + 1500L)
								body = "{\"ok\":true,\"accNorm\":1.0,\"magNorm\":{${vals.joinToString(",")}}}"
							}
						}
					} else {
						status = 405
					}
					val bytes = body.toByteArray(Charsets.UTF_8)
					ex.sendResponseHeaders(status, if (status == 204) -1 else bytes.size.toLong())
					if (status != 204) ex.responseBody.use { it.write(bytes) }
				} catch (e: Exception) {
					LogManager.warning("[Rebocap] Orientation API error: ${e.message}")
				} finally {
					ex.close()
				}
			}
			// Restore remembered default node IDs (stored per chip ID in rebocap-ids.txt).
			// POST /rebocap/restoreids?node=N|-1  (N = one tracker, -1 = all online trackers)
			// GET  /rebocap/restoreids           -> same status JSON as /rebocap/nodeid
			server.createContext("/rebocap/restoreids") { ex ->
				try {
					ex.responseHeaders.add("Access-Control-Allow-Origin", "*")
					ex.responseHeaders.add("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
					ex.responseHeaders.add("Access-Control-Allow-Headers", "*")
					ex.responseHeaders.add("Content-Type", "application/json")
					var body = "{\"ok\":false}"
					var status = 200
					if (ex.requestMethod.equals("OPTIONS", true)) {
						status = 204
					} else if (ex.requestMethod.equals("GET", true)) {
						body = nodeIdStatusJson()
					} else if (ex.requestMethod.equals("POST", true)) {
						val q = parseQuery(ex.requestURI.rawQuery)
						val nodeParam = q["node"]?.toIntOrNull() ?: -1
						if (nodeParam != -1 && nodeParam !in 0..14) {
							status = 400
							body = "{\"ok\":false,\"error\":\"need node 0..14 or -1\"}"
						} else {
							val err = startRestore(if (nodeParam == -1) null else nodeParam)
							if (err == null) {
								body = "{\"ok\":true}"
							} else if (err == "no node ID changes needed") {
								body = "{\"ok\":true,\"message\":\"$err\"}"
							} else {
								status = if (err.contains("in progress")) 409 else 400
								body = "{\"ok\":false,\"error\":\"${err.replace("\"", "'")}\"}"
							}
						}
					} else {
						status = 405
					}
					val bytes = body.toByteArray(Charsets.UTF_8)
					ex.sendResponseHeaders(status, if (status == 204) -1 else bytes.size.toLong())
					if (status != 204) ex.responseBody.use { it.write(bytes) }
				} catch (e: Exception) {
					LogManager.warning("[Rebocap] Restore IDs API error: ${e.message}")
				} finally {
					ex.close()
				}
			}
			// Node-ID change over the air: normal 0x23 command variant with CRC-16 at body[30..31]
			// (verified live on firmware v19: node 7 -> 8 -> 7, persisted in tracker flash).
			//   GET  /rebocap/nodeid                       -> {"busy":..,"phase":..,"message":..,"result":..}
			//   POST /rebocap/nodeid?node=OLD&new=NEW      -> starts the change (persists on tracker + dongle!)
			server.createContext("/rebocap/nodeid") { ex ->
				try {
					ex.responseHeaders.add("Access-Control-Allow-Origin", "*")
					ex.responseHeaders.add("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
					ex.responseHeaders.add("Access-Control-Allow-Headers", "*")
					ex.responseHeaders.add("Content-Type", "application/json")
					var body = "{\"ok\":false}"
					var status = 200
					val method = ex.requestMethod.uppercase()
					if (method == "OPTIONS") {
						status = 204
					} else if (method == "GET") {
						body = nodeIdStatusJson()
					} else if (method == "POST") {
						val q = parseQuery(ex.requestURI.rawQuery)
						val oldId = q["node"]?.toIntOrNull()
						val newId = q["new"]?.toIntOrNull()
						if (oldId == null || newId == null) {
							status = 400
							body = "{\"ok\":false,\"error\":\"need node (current id) and new (new id)\"}"
						} else {
							val err = requestNodeIdChange(oldId, newId)
							if (err == null) {
								body = "{\"ok\":true}"
							} else {
								status = 400
								body = "{\"ok\":false,\"error\":\"${err.replace("\"", "'")}\"}"
							}
						}
					} else {
						status = 405
					}
					val bytes = body.toByteArray(Charsets.UTF_8)
					ex.sendResponseHeaders(status, if (status == 204) -1 else bytes.size.toLong())
					if (status != 204) ex.responseBody.use { it.write(bytes) }
				} catch (e: Exception) {
					LogManager.warning("[Rebocap] Node-ID API error: ${e.message}")
				} finally {
					ex.close()
				}
			}
			server.createContext("/rebocap/identify") { ex ->
				try {
					ex.responseHeaders.add("Access-Control-Allow-Origin", "*")
					ex.responseHeaders.add("Access-Control-Allow-Methods", "POST, OPTIONS")
					ex.responseHeaders.add("Content-Type", "application/json")
					var body = "{\"ok\":false}"
					var status = 200
					if (ex.requestMethod.equals("OPTIONS", true)) {
						status = 204
					} else if (ex.requestMethod.equals("POST", true)) {
						val q = parseQuery(ex.requestURI.rawQuery)
						val node = q["node"]?.toIntOrNull()
						val seconds = (q["seconds"]?.toIntOrNull() ?: 8).coerceIn(1, 60)
						if (node == null || node !in 0..14) {
							status = 400
							body = "{\"ok\":false,\"error\":\"need node 0..14\"}"
						} else {
							identifyUntil[node] = System.currentTimeMillis() + seconds * 1000L
							LogManager.info("[Rebocap] Identify node $node: blinking red/blue for ${seconds}s")
							body = "{\"ok\":true,\"seconds\":$seconds}"
						}
					} else {
						status = 405
					}
					val bytes = body.toByteArray(Charsets.UTF_8)
					ex.sendResponseHeaders(status, if (status == 204) -1 else bytes.size.toLong())
					if (status != 204) ex.responseBody.use { it.write(bytes) }
				} catch (e: Exception) {
					LogManager.warning("[Rebocap] Identify API error: ${e.message}")
				} finally {
					ex.close()
				}
			}
			server.executor = null
			server.start()
			LogManager.info("[Rebocap] Control API listening on http://127.0.0.1:21111/rebocap/rgb")
		} catch (e: Exception) {
			LogManager.warning("[Rebocap] Could not start control API on port 21111: ${e.message}")
		}
	}

	private fun fmt(pattern: String, value: Number): String =
		String.format(java.util.Locale.US, pattern, value.toDouble())

	private fun parseQuery(query: String?): Map<String, String> {
		if (query.isNullOrEmpty()) return emptyMap()
		val out = HashMap<String, String>()
		for (part in query.split('&')) {
			val i = part.indexOf('=')
			if (i <= 0) continue
			out[java.net.URLDecoder.decode(part.substring(0, i), "UTF-8")] =
				java.net.URLDecoder.decode(part.substring(i + 1), "UTF-8")
		}
		return out
	}

	private fun saveRgbConfig() {
		val file = rgbConfigFile() ?: return
		try {
			val sb = StringBuilder()
			sb.append("# Rebocap tracker LED colours (native SlimeVR integration)\n")
			sb.append("# Format: <rebocap node>=<R>,<G>,<B>  (0-255), reloaded automatically while SlimeVR runs.\n")
			for ((n, c) in rgbByNode.entries.sortedBy { it.key }) sb.append("$n=${c[0]},${c[1]},${c[2]}\n")
			file.writeText(sb.toString())
			// We just wrote the file ourselves; avoid an unnecessary reload log ping-pong.
			lastRgbMtime = file.lastModified()
		} catch (e: Exception) {
			LogManager.warning("[Rebocap] Could not save rebocap-rgb.txt: ${e.message}")
		}
	}

	private fun rgbConfigFile(): java.io.File? {
		val appData = System.getenv("APPDATA") ?: return null
		return java.io.File(appData, "dev.slimevr.SlimeVR\\rebocap-rgb.txt")
	}

	private fun reloadRgbConfig() {
		val file = rgbConfigFile() ?: return
		if (!file.isFile) return
		val mtime = file.lastModified()
		if (mtime == lastRgbMtime) return
		lastRgbMtime = mtime
		val parsed = HashMap<Int, IntArray>()
		try {
			for (raw in file.readLines()) {
				val line = raw.substringBefore('#').trim()
				if (line.isEmpty()) continue
				val eq = line.indexOf('=')
				if (eq <= 0) continue
				val node = line.substring(0, eq).trim().toIntOrNull() ?: continue
				val parts = line.substring(eq + 1).split(',').map { it.trim().toIntOrNull() ?: -1 }
				if (node in 0..14 && parts.size >= 3 && parts.take(3).all { it in 0..255 }) {
					parsed[node] = intArrayOf(parts[0], parts[1], parts[2])
				}
			}
		} catch (e: Exception) {
			LogManager.warning("[Rebocap] Failed to read rebocap-rgb.txt: ${e.message}")
			return
		}
		rgbByNode.clear()
		rgbByNode.putAll(parsed)
		if (parsed.isNotEmpty()) {
			LogManager.info("[Rebocap] LED colours loaded for nodes ${parsed.keys.sorted()}")
		}
	}

	private fun recordDump(frame: ByteArray, now: Long) {
		val w = dumpWriter ?: return
		if (now > dumpUntil) {
			try {
				w.close()
			} catch (_: Exception) {
			}
			dumpWriter = null
			LogManager.info("[Rebocap] Raw frame dump finished")
			return
		}
		try {
			w.write(now.toString())
			w.write(" ")
			w.write(frame.joinToString("") { "%02x".format(it.toInt() and 0xFF) })
			w.newLine()
		} catch (e: Exception) {
			LogManager.warning("[Rebocap] Dump write failed: ${e.message}")
			try {
				w.close()
			} catch (_: Exception) {
			}
			dumpWriter = null
		}
	}

	private fun sendRgb(dongle: RebocapDongle, node: Int, color: IntArray, quiet: Boolean = false) {
		// 0x41 set_rgb: colour at frame bytes 31,32,33 (payload offsets 19,20,21).
		val payload = ByteArray(22)
		payload[19] = color[0].toByte()
		payload[20] = color[1].toByte()
		payload[21] = color[2].toByte()
		dongle.write(hostFrame(0x41, node, nextMsg(), payload, workBit = true))
		if (!quiet) LogManager.info("[Rebocap] Set node $node RGB to ${color[0]},${color[1]},${color[2]}")
	}

	private fun hostFrame(cmd: Int, target: Int, msg: Int, payload: ByteArray, workBit: Boolean): ByteArray {
		val f = ByteArray(36)
		f[0] = 0xEA.toByte()
		f[1] = 0xEA.toByte()
		f[2] = cmd.toByte()
		f[3] = 0
		f[4] = 0xC8.toByte()
		f[5] = target.toByte()
		val mn = (if (workBit) 0x8000 else 0) or (msg and 0x7FFF)
		f[6] = (mn and 0xFF).toByte()
		f[7] = ((mn shr 8) and 0xFF).toByte()
		System.arraycopy(payload, 0, f, 12, minOf(payload.size, 22))
		f[34] = 0xAF.toByte()
		f[35] = 0xAF.toByte()
		return f
	}

	private fun extractFrames(chunk: ByteArray): List<ByteArray> {
		rx.write(chunk)
		val all = rx.toByteArray()
		val out = ArrayList<ByteArray>()
		var pos = 0
		while (true) {
			var s = -1
			var i = pos
			while (i < all.size - 1) {
				if (all[i] == 0xAE.toByte() && all[i + 1] == 0xAE.toByte()) {
					s = i
					break
				}
				i++
			}
			if (s < 0) {
				pos = maxOf(pos, all.size - 1)
				break
			}
			if (all.size - s < 36) {
				pos = s
				break
			}
			if (all[s + 34] == 0xFA.toByte() && all[s + 35] == 0xFA.toByte()) {
				out.add(all.copyOfRange(s, s + 36))
				pos = s + 36
			} else {
				pos = s + 1
			}
		}
		rx.reset()
		if (pos < all.size) rx.write(all, pos, all.size - pos)
		return out
	}

	private fun processReceiverFrame(frame: ByteArray, now: Long) {
		// Class-D (low nibble D): body[2]=host cfg, body[3..6]=receiver record word,
		// body[7..10]=RF vector, body[11..12]=bank selector (0x53/0xA6/0xF9),
		// body[13..14]=sentinel/overflow mask, body[15..29]=per-node sync-difference
		// slot bytes (FF sentinel), body[30..31]=receiver firmware u16 LE.
		// Native validates the duplicated selector and rejects mismatches.
		val sel0 = frame[13].toInt() and 0xFF
		val sel1 = frame[14].toInt() and 0xFF
		if (sel0 != sel1) return
		val bank = when (sel0) {
			0x53 -> 0
			0xA6 -> 1
			0xF9 -> 2
			else -> return
		}
		receiver.hostCfg = frame[4].toInt() and 0xFF
		receiver.recordWord = (5..8).joinToString("") { "%02x".format(frame[it].toInt() and 0xFF) }
		receiver.rfVector = (9..12).joinToString("") { "%02x".format(frame[it].toInt() and 0xFF) }
		val validity = (frame[15].toInt() and 0xFF) or ((frame[16].toInt() and 0xFF) shl 8)
		synchronized(receiver) {
			receiver.bankValidity[bank] = validity
			receiver.bankSlots[bank] = frame.copyOfRange(17, 32)
			receiver.bankSeen[bank] = true
			receiver.lastSeen = now
			val fw = (frame[32].toInt() and 0xFF) or ((frame[33].toInt() and 0xFF) shl 8)
			if (fw in 1..250) receiver.firmware = fw
		}
	}

	private fun receiverJson(): String {
		synchronized(receiver) {
			val sb = StringBuilder("{")
			sb.append("\"firmware\":").append(receiver.firmware ?: 0)
			sb.append(",\"hostCfg\":").append(receiver.hostCfg)
			sb.append(",\"recordWord\":\"${receiver.recordWord}\"")
			sb.append(",\"rfVector\":\"${receiver.rfVector}\"")
			sb.append(",\"lastSeenMs\":").append(if (receiver.lastSeen > 0) System.currentTimeMillis() - receiver.lastSeen else -1L)
			sb.append(",\"banks\":{")
			var first = true
			for (b in 0 until 3) {
				if (!receiver.bankSeen[b]) continue
				if (!first) sb.append(",")
				first = false
				sb.append("\"$b\":{\"validity\":${receiver.bankValidity[b]},\"slots\":[")
				sb.append(receiver.bankSlots[b].joinToString(",") { (it.toInt() and 0xFF).toString() })
				sb.append("]}")
			}
			sb.append("}}")
			return sb.toString()
		}
	}

	private fun processFrame(frame: ByteArray, now: Long) {
		val type = frame[2].toInt() and 0xFF
		val nibble = type and 0x0F
		// Dongle receiver diagnostics have body[2] = host cfg (0xC8), not a node id;
		// handle before the node range guard.
		if (nibble == 0x0D) {
			processReceiverFrame(frame, now)
			return
		}
		val node = frame[4].toInt() and 0xFF
		if (node > 14) return

		// Types with low nibble 9: 0x09/0x19 (chip id + gyro + RSSI) and
		// 0xE9/0xF9 (status: battery + firmware version).
		if (nibble == 9) {
			val high = type and 0xE0
			val pad: ByteArray? = if (high != 0xE0) frame.copyOfRange(13, 29) else null
			// Detect a tracker showing up under a new node ID during a node-ID change sweep;
			// this also migrates its NodeState from the old ID to the new one.
			if (pad != null) handleNodeIdFrame(node, pad)
			val st = nodes.computeIfAbsent(node) { NodeState(it) }
			if (pad != null) {
				// 0x09 / 0x19: body[0x0b..0x1a] (frame[13..28]) is the 16-byte chip id,
				// which is also the XOR whitening pad for this node's 0x18 frames.
				st.chipPad = pad
				rememberTrackerChip(node, pad)
				// body[4..6] (frame[6..8]) = raw gyro X,Y,Z as signed int8 (for gyro bias calibration).
				val gx = frame[6].toInt()
				val gy = frame[7].toInt()
				val gz = frame[8].toInt()
				st.gyroRaw = intArrayOf(gx, gy, gz)
				calibrator.onGyro(node, gx, gy, gz)
			}
			// Shared status fields on BOTH 0x09/0x19 and 0xE9/0xF9 (body offsets +2):
			// body[7]=flags (bit0 FlashError, bits1..3 merge, bit4 battery normalise),
			// body[8]=tracker-side RSSI, body[9..10]=battery voltage mV,
			// body[27..29]=reported RGB, body[30]=HardwareCheck i8, body[31]=0x75 RegisterCheck.
			val flags = frame[9].toInt() and 0xFF
			st.statusFlags = flags
			st.mergeMode = (flags ushr 1) and 0x07
			st.flashError = (flags and 0x01) != 0
			val mv = u16(frame, 11)
			var voltage = mv / 1000f
			if ((flags and 0x10) != 0) voltage = RebocapBattery.normalizeVoltage(voltage)
			st.batteryRawMv = mv
			st.batteryVoltageV = voltage
			val pct = RebocapBattery.voltageToPercent(voltage)
			st.batteryPct = pct
			st.tracker?.batteryLevel = pct
			val hwSigned = frame[32].toInt() // signed byte i8(body[30])
			st.hwByte = hwSigned and 0xFF
			st.hardwareCheck = hwSigned
			val tail = frame[33].toInt() and 0xFF
			st.tailMarker = tail
			st.registerCheck = tail == 0x75
			st.reportedRgb = intArrayOf(frame[29].toInt() and 0xFF, frame[30].toInt() and 0xFF, frame[31].toInt() and 0xFF)
			// Tracker-side RSSI (receiver of host RF): body[8]; EWMA 0.7/0.3 of (value-110).
			val rssiRaw = frame[10].toInt()
			st.rssiEwma = 0.7f * st.rssiEwma + 0.3f * (rssiRaw - 110f)
			val rssiDbm = Math.round(st.rssiEwma)
			if (st.rssi != rssiDbm) {
				st.rssi = rssiDbm
				st.tracker?.signalStrength = rssiDbm
			}
			if (high == 0xE0) {
				// Extended status frame: body[0x17..0x18] (frame[25..26]) = tracker firmware version.
				val ver = (frame[25].toInt() and 0xFF) or ((frame[26].toInt() and 0xFF) shl 8)
				if (ver in 1..250 && st.fw != ver) {
					st.fw = ver
					st.device?.firmwareVersion = "rebocap-dongle-t$ver"
					LogManager.info("[Rebocap] Node $node firmware version $ver")
				}
				// body[0x0b..0x10] (frame[13..18]) = i16 gyro triple; body[0x11..0x14]
				// (frame[19..22]) = u32 uptime (seconds, inferred); body[0x15..0x16]
				// (frame[23..24]) = frequency-offset sample (signed 11-bit, NOT battery %).
				st.statusGyro = intArrayOf(i16(frame, 13), i16(frame, 15), i16(frame, 17))
				val uptime = (frame[19].toLong() and 0xFF) or ((frame[20].toLong() and 0xFF) shl 8) or
					((frame[21].toLong() and 0xFF) shl 16) or ((frame[22].toLong() and 0xFF) shl 24)
				val prevUptime = st.uptimeSec
				if (prevUptime != null && uptime < prevUptime && prevUptime - uptime > 5L) {
					// Backward uptime jump (reboot/wrap) invalidates cached 0x4A offsets.
					st.calib4AValid = false
					st.imuAcceptedSince4A = 0
				}
				st.uptimeSec = uptime
				st.statusCounter = uptime
				// Native sign-extends the low 11 bits: raw 0x07FC -> -4, then EWMA 0.95/0.05.
				val rawFreq = signExtend11(i16(frame, 23))
				val prevFreq = st.freqOffset
				st.freqOffset = if (prevFreq == null) rawFreq.toFloat() else 0.95f * prevFreq + 0.05f * rawFreq
			}
			return
		}

		// Tracker-reported calibration frames: 0x0a offsets, 0x1a/0x2a/0x3a matrices.
		if (nibble == 0xA) {
			processCalibFrame(frame, node)
			return
		}

		// Types with low nibble 8 (0x18 live IMU; 0x08/0x28/0x38 variants).
		if (nibble != 8) return

		val st = nodes.computeIfAbsent(node) { NodeState(it) }
		// Receiver-observed RSSI (receiver received tracker RF): dongle stamps the
		// forwarded IMU body[3] (frame[5]); native EWMA 0.7/0.3 of (i8(value)-110).
		val recRssiRaw = frame[5].toInt()
		st.receiverRssiEwma = 0.7f * st.receiverRssiEwma + 0.3f * (recRssiRaw - 110f)
		val recRssi = Math.round(st.receiverRssiEwma)
		if (st.receiverRssi != recRssi) st.receiverRssi = recRssi
		val pad = st.chipPad ?: return // like native: wait for the node's chip id first

		// Un-whiten body[0x06..0x1d] using the chip-id pad and the u16 key at body[0x1e..0x1f].
		val b = frame.copyOf()
		val k0 = b[32].toInt()
		val k1 = b[33].toInt()
		for (i in 0 until 16) {
			val k = if ((i and 1) == 0) k0 else k1
			b[8 + i] = (b[8 + i].toInt() xor (pad[i].toInt() and 0xFF) xor (k and 0xFF)).toByte()
		}
		for (i in 0 until 8) {
			val k = if ((i and 1) == 0) k0 else k1
			b[24 + i] = (b[24 + i].toInt() xor (pad[i].toInt() and 0xFF) xor (k and 0xFF)).toByte()
		}

		val w = i16(b, 8)
		val x = i16(b, 10)
		val y = i16(b, 12)
		val z = i16(b, 14)
		val mx = i16(b, 22)
		val my = i16(b, 24)
		val mz = i16(b, 26)

		// Native validation: |q| / 30000 must be within [0.99, 1.01], else drop the frame.
		val norm = kotlin.math.sqrt((w * w + x * x + y * y + z * z).toDouble()) / 30000.0
		if (norm < 0.99 || norm > 1.01) return
		// Native expires the cached 0x4A alternate offsets after 1000 accepted IMU frames.
		if (st.calib4AValid) {
			st.imuAcceptedSince4A++
			if (st.imuAcceptedSince4A >= 1000) {
				st.calib4AValid = false
				st.imuAcceptedSince4A = 0
			}
		}

		val tracker = st.tracker ?: createTracker(st) ?: return
		st.lastSeen = now

		// SlimeVR's Home screen "ping" (ms): Rebocap has no RTT/ping field, so use a
		// rolling average of the interval between accepted IMU frames (last 60 frames).
		val prevImuAt = st.lastImuAt
		if (prevImuAt > 0) {
			val dt = (now - prevImuAt).toFloat()
			if (dt > 250f) {
				// Pause/sleep/reconnect: don't carry a stale average or huge gap into it.
				st.frameIntervals.clear()
				st.frameIntervalMs = null
				tracker.ping = null
			} else if (dt >= 1f) {
				st.frameIntervals.addLast(dt)
				while (st.frameIntervals.size > 60) st.frameIntervals.removeFirst()
				var sum = 0f
				for (v in st.frameIntervals) sum += v
				val avg = sum / st.frameIntervals.size
				st.frameIntervalMs = avg
				tracker.ping = Math.round(avg)
			}
		}
		st.lastImuAt = now

		// Magnetometer raw counts -> calibrated gauss (native: trans*(raw-offset)*0.0015)
		// -> microtesla (x100) and mGauss for SlimeVR's vector. If the tracker's own
		// calibration frames have not arrived yet, fall back to raw * 0.15 uT.
		val rawMag3 = intArrayOf(mx, my, mz)
		st.rawMag = rawMag3
		val calMag = calibratedMag(st, rawMag3)
		val ux = calMag?.get(0)?.times(100f) ?: (mx * MAG_UT_SCALE)
		val uy = calMag?.get(1)?.times(100f) ?: (my * MAG_UT_SCALE)
		val uz = calMag?.get(2)?.times(100f) ?: (mz * MAG_UT_SCALE)
		st.magUT = floatArrayOf(ux, uy, uz)
		tracker.setMagVector(Vector3(ux * 10f, uy * 10f, uz * 10f)) // 1 uT = 10 mGauss
		calibrator.onMag(node, mx.toDouble(), my.toDouble(), mz.toDouble())

		// Clean onboard quaternion (body -> earth, Z-up, scale 30000).
		var q = Quart(w / 30000.0, x / 30000.0, y / 30000.0, z / 30000.0)
		val prev = st.lastQ
		if (prev != null && (q.w * prev.w + q.x * prev.x + q.y * prev.y + q.z * prev.z) < 0.0) {
			q = -q // hemisphere continuity (q and -q are the same rotation)
		}
		st.lastQ = q
		val out = rebocapToSlimeVR(q)
		st.outQuat = out
		if (tracker.status == TrackerStatus.TIMED_OUT || tracker.status == TrackerStatus.DISCONNECTED) {
			tracker.status = TrackerStatus.OK
		}
		val rot = Quaternion(out.w.toFloat(), out.x.toFloat(), out.y.toFloat(), out.z.toFloat())
		tracker.setRotation(rot)
		// Raw accelerometer (body frame, remapped (y, x, -z) like the Rebocap native code),
		// converted to g (native scale 0.00024414435 g/LSB).  Remove gravity in the body
		// frame so SlimeVR's tap detection (TapDetectionManager) sees linear acceleration.
		val accelScale = 0.00024414435f
		// Rebocap's calibrated accel/gyro body frame is (rawY, rawX, -rawZ).  The output
		// quaternion applies bodyFix = 180 deg about Y, so express acceleration in the new
		// body frame too: (x, y, z) -> (-x, y, -z) = (-rawY, rawX, rawZ).
		val axB = -i16(b, 18) * accelScale // new body X
		val ayB = i16(b, 16) * accelScale // new body Y
		val azB = i16(b, 20) * accelScale // new body Z
		val upBody = rot.inv().sandwich(Vector3(0f, 1f, 0f))
		val linX = axB - upBody.x
		val linY = ayB - upBody.y
		val linZ = azB - upBody.z
		tracker.setAcceleration(Vector3(linX, linY, linZ))
		// Tap detection is muted briefly after power/restart commands (reboot accel transient).
		tracker.tapAccelGain = if (now < tapSuppressUntil) 0f else 4f
		val linG = kotlin.math.sqrt(linX * linX + linY * linY + linZ * linZ)
		st.linAccelG = linG
		st.accelTotalG = kotlin.math.sqrt(axB * axB + ayB * ayB + azB * azB)
		st.frameCount++
		// Diagnostic: keep a short-lived peak and log noticeable impacts (tap debugging).
		if (now - st.peakAccelAt > 600L) {
			st.peakAccelG = 0f
			st.peakAccelAt = now
		}
		if (linG > st.peakAccelG) st.peakAccelG = linG
		if (linG > 1.2f && now - st.lastAccelLog > 250L) {
			st.lastAccelLog = now
			LogManager.info("[Rebocap] Node $node accel spike %.2f g".format(java.util.Locale.US, linG))
		}
		tracker.dataTick()
	}

	private fun createTracker(st: NodeState): Tracker? {
		val device = RebocapDevice(st.node)
		st.fw?.let { device.firmwareVersion = "rebocap-dongle-t$it" }
		VRServer.instance.deviceManager.addDevice(device)
		val position = POSITION_BY_NODE[st.node]
		val label = POSITION_LABEL[st.node] ?: "Node ${st.node}"
		val tracker = Tracker(
			device,
			VRServer.getNextLocalTrackerId(),
			"rebocap:${device.hardwareIdentifier}/0",
			"Rebocap $label",
			position,
			trackerNum = 0,
			hasRotation = true,
			hasAcceleration = true,
			userEditable = true,
			// ST LSM6DSR-family IMU confirmed by firmware WHO_AM_I (SPI reg 0x0F == 0x6B);
			// LSM6DSR is the leading candidate in the hardware analysis.
			imuType = IMUType.LSM6DSR,
			allowFiltering = true,
			allowReset = true,
			allowMounting = true,
			usesTimeout = true,
			magStatus = MagnetometerStatus.ENABLED,
			trackerDataType = TrackerDataType.ROTATION,
		)
		// Rebocap's ±8 g accelerometer gives tap spikes of ~1.5-2.5 g (vs 6 g delta
		// expected by SlimeVR's TapDetection); boost acceleration for tap detection only.
		// Also allow a slightly longer gap between taps (0.54 s per tap instead of 0.3 s).
		tracker.tapAccelGain = 4f
		tracker.tapWindowScale = 1.8f
		if (System.currentTimeMillis() < tapSuppressUntil) tracker.tapAccelGain = 0f
		device.trackers[0] = tracker
		st.device = device
		st.tracker = tracker
		st.batteryPct?.let { tracker.batteryLevel = it }
		st.rssi?.let { tracker.signalStrength = it }
		trackersConsumer.accept(tracker)
		tracker.status = TrackerStatus.OK
		LogManager.info("[Rebocap] Added tracker node ${st.node} -> ${position?.name ?: "unassigned"} (fw ${st.fw ?: "?"})")
		return tracker
	}

	private fun i16(b: ByteArray, off: Int): Int {
		val lo = b[off].toInt() and 0xFF
		val hi = b[off + 1].toInt()
		return (hi shl 8) or lo
	}

	companion object {
		private const val WAKE_INTERVAL_MS = 15_000L

		// Raw magnetometer counts -> microtesla: native scale is raw * 0.0015 gauss,
		// and 1 gauss = 100 uT, so 0.15 uT per count.
		private const val MAG_UT_SCALE = 0.15f

		private val POSITION_BY_NODE: Map<Int, TrackerPosition> = mapOf(
			0 to TrackerPosition.WAIST,
			1 to TrackerPosition.LEFT_UPPER_LEG,
			2 to TrackerPosition.RIGHT_UPPER_LEG,
			3 to TrackerPosition.LEFT_LOWER_LEG,
			4 to TrackerPosition.RIGHT_LOWER_LEG,
			5 to TrackerPosition.LEFT_FOOT,
			6 to TrackerPosition.RIGHT_FOOT,
			7 to TrackerPosition.CHEST,
			8 to TrackerPosition.HEAD,
			9 to TrackerPosition.LEFT_UPPER_ARM,
			10 to TrackerPosition.RIGHT_UPPER_ARM,
			11 to TrackerPosition.LEFT_LOWER_ARM,
			12 to TrackerPosition.RIGHT_LOWER_ARM,
			13 to TrackerPosition.LEFT_HAND,
			14 to TrackerPosition.RIGHT_HAND,
		)

		private val POSITION_LABEL: Map<Int, String> = mapOf(
			0 to "Waist",
			1 to "Left Upper Leg",
			2 to "Right Upper Leg",
			3 to "Left Lower Leg",
			4 to "Right Lower Leg",
			5 to "Left Foot",
			6 to "Right Foot",
			7 to "Chest",
			8 to "Head",
			9 to "Left Upper Arm",
			10 to "Right Upper Arm",
			11 to "Left Lower Arm",
			12 to "Right Lower Arm",
			13 to "Left Hand",
			14 to "Right Hand",
		)
	}
}
