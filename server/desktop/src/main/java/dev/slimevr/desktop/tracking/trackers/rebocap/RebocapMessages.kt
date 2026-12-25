package dev.slimevr.desktop.tracking.trackers.rebocap

/**
 * Host -> dongle command frames for Rebocap calibration, verified byte-for-byte
 * against the Rebocap desktop app's `drive.Msg` encoders (captured via live
 * instrumentation; see analysis/payloads/rb_cal_0*.py and rb_cal_*.json).
 *
 * A 36-byte USB frame is `EA EA <32-byte body> AF AF`.
 * Body layout for pkg_type=1 "host sync" commands:
 *   body[0]    pkg_type | (cmd << 4)      (pkg_type = 1 for host commands)
 *   body[1]    0
 *   body[2]    0xC8 (host id)
 *   body[3]    target tracker node 0..14
 *   body[4..5] msg id u16 LE with bit 0x8000 (ack/work) set
 *   body[6..9] 0
 *   payload starts at body[10] for MsgSyncData/MsgSyncRGB, but at body[8] for
 *   MsgSyncDataTrans (24-byte payload) and MsgSyncOrientation.
 *
 * Commands (MsgSyncDataCmd):
 *   1 ACC_OFFSET   float3 (body[10..21]), scale=1.0
 *   2 GYRO_OFFSET  float3, scale=1.0
 *   3 MAG_OFFSET   float3 + mag_scale float (body[24..27])
 *   4 RGB          rgb at body[29..31] (MsgSyncRGB)
 *   5 MERGE_MODE   merge_mode u8 body[22], scale float body[24..27] (=1.0),
 *                  mag_reject u8 body[28], then CRC16 at body[30..31]
 *   6 ACC_SCALE    MsgSyncDataTrans
 *   7 GYRO_SCALE   MsgSyncDataTrans
 *   8 MAG_SCALE    MsgSyncDataTrans
 *
 * CRC16 (body[30..31] u16 LE) is CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF)
 * computed over body bytes [0, 2, 3, 4, 5, 10..29] in that order.
 *
 * MsgSyncDataTrans payload (body[8..31]) = 12 uint16 LE words: the 9 values of
 * the 3x3 pos matrix row-major, then 3 neg-matrix diagonal values.  Diagonals
 * are encoded as trunc((x - 0.85) * 150000) (0 when x < 0.88), off-diagonals as
 * trunc(float32(x + 0.2) * 150000), clamped to 0..59999.
 *
 * MsgSyncOrientation (pkg_type 7, cmd 0 -> body[0]=0x07): body[11]=0x24,
 * body[24..27] = acc_norm float, body[28..31] = mag_norm float (verified with
 * distinct constructor values: `acc_mag_norm = [acc_norm, mag_norm]`).
 * ReadUtil.send_reset_orientation takes {node: (acc_norm, mag_norm)}.
 *
 * AHRS mode (MsgSyncAHRSMode, cmd 10 -> body[0]=0xA1): body[22] = 0 (False) or
 * 10 (True/1/10) for the use_legacy_ahrs selector.
 *
 * Anti-magnetic strength (captured from ReadUtil.send_update_mag_reject): the
 * app re-sends MAG_OFFSET (cmd 3) with the node's *current* mag offsets and
 * mag_scale and body[28] = 41 - value (value range 1..40; 12 -> 29).
 */
object RebocapMessages {
	const val HOST_NODE = 0xC8
	const val MERGE_MODE_9_AHRS = 0
	const val MERGE_MODE_6_AHRS = 1
	const val MERGE_MODE_3_AHRS = 2
	const val MERGE_MODE_6_AHRS_NEW = 3
	const val MERGE_MODE_9_AHRS_NEW = 4

	const val CMD_ACC_OFFSET = 1
	const val CMD_GYRO_OFFSET = 2
	const val CMD_MAG_OFFSET = 3
	const val CMD_RGB = 4
	const val CMD_MERGE_MODE = 5
	const val CMD_ACC_SCALE = 6
	const val CMD_GYRO_SCALE = 7
	const val CMD_MAG_SCALE = 8

	private val CRC_INDICES = intArrayOf(0, 2, 3, 4, 5, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29)
	private val DIAGONAL = booleanArrayOf(true, false, false, false, true, false, false, false, true, true, true, true)

	/** Wrap a 32-byte body into a 36-byte USB frame. */
	fun wrap(body: ByteArray): ByteArray {
		require(body.size == 32) { "body must be 32 bytes" }
		val f = ByteArray(36)
		f[0] = 0xEA.toByte()
		f[1] = 0xEA.toByte()
		System.arraycopy(body, 0, f, 2, 32)
		f[34] = 0xAF.toByte()
		f[35] = 0xAF.toByte()
		return f
	}

	fun baseBody(pkgType: Int, cmd: Int, target: Int, msgId: Int): ByteArray {
		val b = ByteArray(32)
		b[0] = (pkgType or (cmd shl 4)).toByte()
		b[1] = 0
		b[2] = HOST_NODE.toByte()
		b[3] = target.toByte()
		val mid = 0x8000 or (msgId and 0x7FFF)
		b[4] = (mid and 0xFF).toByte()
		b[5] = ((mid ushr 8) and 0xFF).toByte()
		return b
	}

	fun putFloatLE(b: ByteArray, off: Int, v: Float) {
		val bits = v.toRawBits()
		b[off] = (bits and 0xFF).toByte()
		b[off + 1] = ((bits ushr 8) and 0xFF).toByte()
		b[off + 2] = ((bits ushr 16) and 0xFF).toByte()
		b[off + 3] = ((bits ushr 24) and 0xFF).toByte()
	}

	fun crc16(payload: ByteArray, indices: IntArray = CRC_INDICES): Int {
		var crc = 0xFFFF
		for (idx in indices) {
			crc = crc xor ((payload[idx].toInt() and 0xFF) shl 8)
			for (i in 0 until 8) {
				crc = if ((crc and 0x8000) != 0) {
					((crc shl 1) xor 0x1021) and 0xFFFF
				} else {
					(crc shl 1) and 0xFFFF
				}
			}
		}
		return crc
	}

	/** MsgSyncData: offsets (cmd 1..3) and merge mode / mag reject (cmd 5). */
	fun syncData(
		cmd: Int,
		target: Int,
		msgId: Int,
		f3: FloatArray = floatArrayOf(0f, 0f, 0f),
		scale: Float = 1.0f,
		mergeMode: Int = 0,
		magReject: Int = 0,
	): ByteArray {
		val b = baseBody(1, cmd, target, msgId)
		putFloatLE(b, 10, f3[0])
		putFloatLE(b, 14, f3[1])
		putFloatLE(b, 18, f3[2])
		b[22] = mergeMode.toByte()
		putFloatLE(b, 24, scale)
		b[28] = magReject.toByte()
		if (cmd == CMD_MERGE_MODE) {
			val crc = crc16(b)
			b[30] = (crc and 0xFF).toByte()
			b[31] = ((crc ushr 8) and 0xFF).toByte()
		}
		return wrap(b)
	}

	/** MsgSyncRGB: 3 bytes at body[29..31]. */
	fun syncRgb(target: Int, msgId: Int, r: Int, g: Int, bl: Int): ByteArray {
		val b = baseBody(1, CMD_RGB, target, msgId)
		b[29] = r.toByte()
		b[30] = g.toByte()
		b[31] = bl.toByte()
		return wrap(b)
	}

	private fun encodeDiag(x: Float): Int {
		// x below the lower limit means "keep/unset" in the app's encoder.
		if (x < 0.88f) return 0
		// Addition in float32, multiply/truncate in double (matches app bytes).
		val v = ((x - 0.85f).toDouble() * 150000.0).toInt()
		return v.coerceIn(0, 59999)
	}

	private fun encodeOffDiag(x: Float): Int {
		val a = x + 0.2f // float32 addition, then double multiply (matches app bytes)
		val v = (a.toDouble() * 150000.0).toInt()
		return v.coerceIn(0, 59999)
	}

	/**
	 * MsgSyncDataTrans: cmd 6 = acc trans, 7 = gyro trans, 8 = mag trans.
	 * pos is the 3x3 positive-half matrix; negDiag the 3 diagonal entries of the
	 * negative-half matrix (the app only stores the diagonal there).
	 */
	fun syncTrans(cmd: Int, target: Int, msgId: Int, pos: Array<FloatArray>, negDiag: FloatArray): ByteArray {
		require(pos.size == 3 && pos.all { it.size == 3 } && negDiag.size == 3)
		val b = baseBody(1, cmd, target, msgId)
		val vals = FloatArray(12)
		for (r in 0 until 3) for (c in 0 until 3) vals[r * 3 + c] = pos[r][c]
		vals[9] = negDiag[0]
		vals[10] = negDiag[1]
		vals[11] = negDiag[2]
		for (i in 0 until 12) {
			val w = if (DIAGONAL[i]) encodeDiag(vals[i]) else encodeOffDiag(vals[i])
			b[8 + 2 * i] = (w and 0xFF).toByte()
			b[9 + 2 * i] = ((w ushr 8) and 0xFF).toByte()
		}
		return wrap(b)
	}

	/**
	 * RF communication channel vectors (from Rebocap app drive.Msg encoding):
	 *  - default channel: [0, 40, 80, 0]   (receiver readback shows 00 28 50 00)
	 *  - channel 1:       [27, 30, 76, 27] (receiver readback 1b 1e 4c 1b)
	 */
	val CHANNEL_DEFAULT = intArrayOf(0, 40, 80, 0)
	val CHANNEL_1 = intArrayOf(27, 30, 76, 27)

	/**
	 * MsgSyncFreqNodeId channel-change frame (cmd 1, pkg_type 3 -> body[0]=0x13),
	 * byte-for-byte the app's ReadUtil.update_freq / update_host_freq encoding:
	 * body[2]=0xC8, body[3]=target (0xFF = RF broadcast to all trackers, 0xC8 = dongle-local),
	 * body[4..5]=plain msg id (no work bit), body[10..13]=freq vector,
	 * body[14]=0x0F (ch_node_id default 15), body[15]=(0x13+sum(body[2..14]))&0xFF,
	 * body[16]=0x60 (freq_offset 96 when target_rssi is None), body[17..31]=0.
	 * The app sends the RF broadcast (trackers still on the old channel) before the
	 * host-local update so both sides switch together.
	 */
	fun channelChange(target: Int, msgId: Int, freq: IntArray): ByteArray {
		require(freq.size == 4) { "freq must be 4 bytes" }
		require(freq.all { it in 0..127 }) { "freq bytes must be 0..127" }
		require(freq[0] == freq[3]) { "freq[0] must equal freq[3]" }
		val b = ByteArray(32)
		b[0] = 0x13
		b[2] = HOST_NODE.toByte()
		b[3] = target.toByte()
		val mid = msgId and 0x7FFF
		b[4] = (mid and 0xFF).toByte()
		b[5] = ((mid ushr 8) and 0x7F).toByte()
		for (i in 0 until 4) b[10 + i] = freq[i].toByte()
		b[14] = 0x0F
		var sum = 0x13
		for (i in 2..14) sum += (b[i].toInt() and 0xFF)
		b[15] = (sum and 0xFF).toByte()
		b[16] = 0x60
		return wrap(b)
	}

	/** MsgSyncOrientation (pkg_type 7, cmd 0): acc_norm at body[24..27], mag_norm at body[28..31]. */
	fun syncOrientation(target: Int, msgId: Int, accNorm: Float, magNorm: Float): ByteArray {
		val b = baseBody(7, 0, target, msgId)
		b[11] = 0x24
		putFloatLE(b, 24, accNorm)
		putFloatLE(b, 28, magNorm)
		return wrap(b)
	}

	private val NODE_ID_CRC_INDICES: IntArray by lazy { intArrayOf(0, 2, 3, 4, 5) + (10..29).toList().toIntArray() }

	/**
	 * Node-ID change frame (body[0] = 0x23), the "normal" variant (body[10] != 0xAE).
	 * Verified live on firmware v19 (node 7 -> 8 -> 7):
	 *   body[0]=0x23, body[1]=0, body[2]=0, body[3]=old ID, body[4..9]=0,
	 *   body[10..13]=0, body[14]=new ID, body[15]=(0x23 + sum(body[2..14])) & 0xFF,
	 *   body[16..29]=0, body[30..31]=CRC-16/CCITT-FALSE over body bytes
	 *   [0, 2, 3, 4, 5, 10..29], little-endian.
	 * The dongle's generic path forwards it to the target tracker (body[3] < 0xC8);
	 * the tracker applies it, recalcs its TDMA slot (newId+1)%15 and saves the record.
	 */
	fun nodeIdChange(oldId: Int, newId: Int): ByteArray {
		val b = ByteArray(32)
		b[0] = 0x23
		b[1] = 0
		b[2] = 0
		b[3] = oldId.toByte()
		b[10] = 0
		b[14] = newId.toByte()
		var sum = 0x23
		for (i in 2..14) sum += (b[i].toInt() and 0xFF)
		b[15] = (sum and 0xFF).toByte()
		val crc = crc16(b, NODE_ID_CRC_INDICES)
		b[30] = (crc and 0xFF).toByte()
		b[31] = ((crc ushr 8) and 0xFF).toByte()
		return wrap(b)
	}

	/**
	 * MsgSyncShutDown / restart (pkg_type 7, cmd 0 -> body[0] = 0x07).
	 * body[11] = 0x23 for restart, 0 for shutdown; body[12] = shutdown delay seconds.
	 * Captured from ReadUtil.send_shutdown (restart=false, sec=0) and
	 * ReadUtil.send_restart (restart=true, sec=0).
	 */
	fun shutdown(target: Int, msgId: Int, restart: Boolean = false, shutdownSec: Int = 0, pkgType: Int = 7, cmd: Int = 0): ByteArray {
		val b = baseBody(pkgType, cmd, target, msgId)
		// baseBody sets the 0x8000 bit; the app's shutdown/restart frames use plain msg ids
		val mid = msgId and 0x7FFF
		b[4] = (mid and 0xFF).toByte()
		b[5] = ((mid ushr 8) and 0xFF).toByte()
		b[11] = if (restart) 0x23 else 0
		b[12] = (shutdownSec and 0xFF).toByte()
		return wrap(b)
	}

	/**
	 * MsgSyncRFPower (pkg_type 1, cmd 9 -> body[0] = 0x91): wire power value at body[23].
	 * The app's ReadUtil.send_update_rf_power(rf_show_power) sends wire = 28 - rf_show_power.
	 */
	fun rfPower(target: Int, msgId: Int, wireValue: Int): ByteArray {
		val b = baseBody(1, 9, target, msgId)
		b[23] = (wireValue and 0xFF).toByte()
		return wrap(b)
	}

	/**
	 * 0x20 activate_node: unicast tracker handshake, 22-byte opaque payload at body[10..31].
	 * Exact framing is proven (body[0]=0x20, msg-ID work bit set, 22 payload bytes), but the
	 * payload is a device-bound credential derived from the tracker identity/AES registration;
	 * no credential producer is available, so zero bytes are NOT a valid activation (they
	 * still go through the auth compare and fail). 0x20 cannot revive a tracker halted by
	 * 0x07 shutdown/restart either (it needs a physical power-on).
	 */
	fun activateNode(target: Int, msgId: Int, payload22: ByteArray): ByteArray {
		require(target in 0..14) { "target must be 0..14" }
		require(payload22.size == 22) { "activation payload must be 22 bytes" }
		val body = baseBody(0, 2, target, msgId) // 0x20
		payload22.copyInto(body, destinationOffset = 10)
		return wrap(body)
	}

	/** MsgSyncAHRSMode (cmd 10): payload byte body[22] = use_legacy selector. */
	fun syncAhrsMode(target: Int, msgId: Int, value: Int): ByteArray {
		val b = baseBody(1, 10, target, msgId)
		b[22] = value.toByte()
		return wrap(b)
	}

	fun hex(frame: ByteArray): String = frame.joinToString("") { "%02x".format(it.toInt() and 0xFF) }
}
