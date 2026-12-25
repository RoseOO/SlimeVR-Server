package dev.slimevr.tracking.trackers.rebocap

import dev.slimevr.tracking.trackers.Device
import dev.slimevr.tracking.trackers.DeviceOrigin
import dev.slimevr.tracking.trackers.Tracker
import dev.slimevr.tracking.trackers.udp.BoardType
import dev.slimevr.tracking.trackers.udp.MCUType
import dev.slimevr.tracking.trackers.udp.MagnetometerStatus

/**
 * Native Rebocap tracker device: one per Rebocap node, WinUSB/WinUsb backed
 * (the USB I/O lives in the desktop module's RebocapTrackerManager).
 */
class RebocapDevice(var nodeNumber: Int) : Device(DeviceOrigin.REBOCAP, true) {
	override var hardwareIdentifier: String = "rebocap:%02X".format(nodeNumber)
	override var name: String? = "Rebocap"
	override var manufacturer: String? = "Rebocap"
	override var boardType: BoardType = BoardType.CUSTOM
	override var mcuType: MCUType = MCUType.UNKNOWN

	fun getTracker(id: Int): Tracker? = trackers[id]

	override suspend fun setMag(status: MagnetometerStatus, sensorId: Int) {
		val tracker = trackers[sensorId] ?: error("Tracker $sensorId not found in device $this")
		tracker.magStatus = status
	}
}
