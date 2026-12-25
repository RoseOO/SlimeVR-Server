package dev.slimevr.desktop.tracking.trackers.rebocap

import com.sun.jna.Library
import com.sun.jna.Memory
import com.sun.jna.Native
import com.sun.jna.Pointer
import com.sun.jna.platform.win32.Kernel32
import com.sun.jna.platform.win32.WinBase
import com.sun.jna.platform.win32.WinNT
import com.sun.jna.ptr.IntByReference
import com.sun.jna.ptr.PointerByReference
import java.io.IOException

/**
 * Minimal WinUSB access to the Rebocap RX dongle (VID_248A:PID_8002, "rebocap_rx_v1").
 *
 * The dongle exposes a vendor-class interface with two bulk endpoints:
 *   EP 0x84 (IN)  - 36-byte RF frames: AE AE <32-byte body> FA FA
 *   EP 0x05 (OUT) - host -> dongle commands (wake_up, activate_node, ...)
 *
 * Uses JNA to call setupapi/winusb directly, so no native bridge or Rebocap
 * software is required.
 */
private interface SetupApiLib : Library {
	fun SetupDiGetClassDevsW(classGuid: Pointer, enumerator: Pointer?, hwndParent: Pointer?, flags: Int): Pointer?
	fun SetupDiEnumDeviceInterfaces(
		deviceInfoSet: Pointer,
		deviceInfoData: Pointer?,
		interfaceClassGuid: Pointer,
		memberIndex: Int,
		deviceInterfaceData: Pointer,
	): Boolean

	fun SetupDiGetDeviceInterfaceDetailW(
		deviceInfoSet: Pointer,
		deviceInterfaceData: Pointer,
		detailData: Pointer?,
		detailDataSize: Int,
		requiredSize: Pointer,
		deviceInfoData: Pointer?,
	): Boolean

	fun SetupDiDestroyDeviceInfoList(deviceInfoSet: Pointer): Boolean
}

private interface Kernel32ExtLib : Library {
	fun GetOverlappedResult(
		hFile: WinNT.HANDLE,
		lpOverlapped: Pointer,
		lpNumberOfBytesTransferred: IntByReference,
		bWait: Boolean,
	): Boolean
}

private interface WinUsbLib : Library {
	fun WinUsb_Initialize(deviceHandle: WinNT.HANDLE, interfaceHandle: PointerByReference): Boolean
	fun WinUsb_Free(interfaceHandle: Pointer): Boolean
	fun WinUsb_ReadPipe(
		interfaceHandle: Pointer,
		pipeId: Byte,
		buffer: Pointer,
		bufferLength: Int,
		bytesRead: IntByReference,
		overlapped: Pointer?,
	): Boolean

	fun WinUsb_WritePipe(
		interfaceHandle: Pointer,
		pipeId: Byte,
		buffer: Pointer,
		bufferLength: Int,
		bytesWritten: IntByReference,
		overlapped: Pointer?,
	): Boolean

	fun WinUsb_AbortPipe(interfaceHandle: Pointer, pipeId: Byte): Boolean
	fun WinUsb_ResetPipe(interfaceHandle: Pointer, pipeId: Byte): Boolean
}

class RebocapDongle {
	companion object {
		const val VENDOR_ID = 0x248A
		const val PRODUCT_ID = 0x8002
		const val EP_IN: Byte = 0x84.toByte()
		const val EP_OUT: Byte = 0x05.toByte()
		const val READ_BUFFER_SIZE = 1024

		private const val ERROR_IO_PENDING = 997
		private const val ERROR_OPERATION_ABORTED = 995
		private const val WAIT_OBJECT_0 = 0
		private const val DIGCF_PRESENT = 0x2
		private const val DIGCF_DEVICEINTERFACE = 0x10

		// GUID_DEVINTERFACE_USB_DEVICE {a5dcbf10-6530-11d2-901f-00c04fb951ed}
		private fun usbDeviceInterfaceGuid(): Memory {
			val m = Memory(16)
			m.setInt(0, 0xA5DCBF10L.toInt())
			m.setShort(4, 0x6530.toShort())
			m.setShort(6, 0x11D2.toShort())
			val tail = byteArrayOf(0x90.toByte(), 0x1F, 0x00, 0xC0.toByte(), 0x4F, 0xB9.toByte(), 0x51, 0xED.toByte())
			m.write(8, tail, 0, tail.size)
			return m
		}

		fun findDonglePaths(): List<String> {
			val setupapi = Native.load("setupapi", SetupApiLib::class.java)
			val guid = usbDeviceInterfaceGuid()
			val h = setupapi.SetupDiGetClassDevsW(guid, null, null, DIGCF_PRESENT or DIGCF_DEVICEINTERFACE) ?: return emptyList()
			if (Pointer.nativeValue(h) == -1L) return emptyList()
			val out = ArrayList<String>()
			try {
				val did = Memory(32)
				val req = Memory(4)
				var i = 0
				while (true) {
					did.clear(32)
					did.setInt(0, 32) // sizeof(SP_DEVICE_INTERFACE_DATA) on x64
					if (!setupapi.SetupDiEnumDeviceInterfaces(h, null, guid, i, did)) break
					req.setInt(0, 0)
					setupapi.SetupDiGetDeviceInterfaceDetailW(h, did, null, 0, req, null)
					val size = req.getInt(0)
					if (size > 0) {
						val detail = Memory(size.toLong())
						detail.setInt(0, 8) // sizeof(SP_DEVICE_INTERFACE_DETAIL_DATA_W) header on x64
						if (setupapi.SetupDiGetDeviceInterfaceDetailW(h, did, detail, size, req, null)) {
							val path = detail.getWideString(4)
							if (path.contains("vid_248a", true) && path.contains("pid_8002", true)) out.add(path)
						}
					}
					i++
				}
			} finally {
				setupapi.SetupDiDestroyDeviceInfoList(h)
			}
			return out
		}
	}

	private var fileHandle: WinNT.HANDLE? = null
	private var interfaceHandle: Pointer? = null
	private var event: WinNT.HANDLE? = null
	private var readBuffer: Memory? = null

	// Raw native memory for OVERLAPPED (x64: Internal@0, InternalHigh@8, Offset@16,
	// OffsetHigh@20, hEvent@24).  Kept as Memory (not a JNA Structure) so JNA never
	// writes stale Java field values back over the kernel-updated Internal/InternalHigh
	// fields between the async call and GetOverlappedResult.
	private var overlapped: Memory? = null
	private val winusb: WinUsbLib = Native.load("winusb", WinUsbLib::class.java)
	private val kernel32ext: Kernel32ExtLib = Native.load("kernel32", Kernel32ExtLib::class.java)

	val isOpen: Boolean
		get() = interfaceHandle != null && fileHandle != null && event != null

	fun open(): Boolean {
		for (path in findDonglePaths()) {
			var handle: WinNT.HANDLE? = null
			try {
				handle = Kernel32.INSTANCE.CreateFile(
					path,
					WinNT.GENERIC_READ or WinNT.GENERIC_WRITE,
					WinNT.FILE_SHARE_READ or WinNT.FILE_SHARE_WRITE,
					null,
					WinNT.OPEN_EXISTING,
					WinNT.FILE_FLAG_OVERLAPPED,
					null,
				)
				if (handle == null || handle == WinNT.INVALID_HANDLE_VALUE) continue
				val ifaceRef = PointerByReference()
				if (!winusb.WinUsb_Initialize(handle, ifaceRef) || ifaceRef.value == null) {
					Kernel32.INSTANCE.CloseHandle(handle)
					continue
				}
				val ev = Kernel32.INSTANCE.CreateEvent(null, true, false, null)
				if (ev == null) {
					winusb.WinUsb_Free(ifaceRef.value)
					Kernel32.INSTANCE.CloseHandle(handle)
					continue
				}
				fileHandle = handle
				interfaceHandle = ifaceRef.value
				event = ev
				readBuffer = Memory(READ_BUFFER_SIZE.toLong())
				overlapped = Memory(64)
				return true
			} catch (e: Throwable) {
				if (handle != null && handle != WinNT.INVALID_HANDLE_VALUE) Kernel32.INSTANCE.CloseHandle(handle)
			}
		}
		return false
	}

	fun close() {
		interfaceHandle?.let { winusb.WinUsb_Free(it) }
		interfaceHandle = null
		event?.let { Kernel32.INSTANCE.CloseHandle(it) }
		event = null
		fileHandle?.let { Kernel32.INSTANCE.CloseHandle(it) }
		fileHandle = null
		readBuffer = null
		overlapped = null
	}

	/** Read one bulk packet from EP 0x84. Returns null on timeout; throws IOException on hard error. */
	@Throws(IOException::class)
	fun read(timeoutMs: Int): ByteArray? {
		val iface = interfaceHandle ?: throw IOException("Dongle is not open")
		val file = fileHandle ?: throw IOException("Dongle is not open")
		val ev = event ?: throw IOException("Dongle is not open")
		val buf = readBuffer ?: throw IOException("Dongle is not open")
		val ov = overlapped ?: throw IOException("Dongle is not open")
		ov.clear(64)
		ov.setPointer(24, ev.pointer)
		Kernel32.INSTANCE.ResetEvent(ev)
		val bytesRead = IntByReference(0)
		val ok = winusb.WinUsb_ReadPipe(iface, EP_IN, buf, READ_BUFFER_SIZE, bytesRead, ov)
		if (!ok) {
			val err = Native.getLastError()
			if (err != ERROR_IO_PENDING) throw IOException("WinUsb_ReadPipe failed: error $err")
			val wait = Kernel32.INSTANCE.WaitForSingleObject(ev, timeoutMs)
			if (wait != WAIT_OBJECT_0) {
				winusb.WinUsb_AbortPipe(iface, EP_IN)
				winusb.WinUsb_ResetPipe(iface, EP_IN)
				return null
			}
			val got = kernel32ext.GetOverlappedResult(file, ov, bytesRead, false)
			if (!got) {
				val e = Native.getLastError()
				if (e == ERROR_OPERATION_ABORTED) return null
				throw IOException("GetOverlappedResult(read) failed: error $e")
			}
		}
		val n = bytesRead.value
		return if (n > 0) buf.getByteArray(0, n) else null
	}

	@Throws(IOException::class)
	fun write(data: ByteArray, timeoutMs: Int = 500): Boolean {
		val iface = interfaceHandle ?: throw IOException("Dongle is not open")
		val file = fileHandle ?: throw IOException("Dongle is not open")
		val ev = event ?: throw IOException("Dongle is not open")
		val mem = Memory(data.size.toLong())
		mem.write(0, data, 0, data.size)
		val ov = overlapped ?: throw IOException("Dongle is not open")
		ov.clear(64)
		ov.setPointer(24, ev.pointer)
		Kernel32.INSTANCE.ResetEvent(ev)
		val written = IntByReference(0)
		val ok = winusb.WinUsb_WritePipe(iface, EP_OUT, mem, data.size, written, ov)
		if (!ok) {
			val err = Native.getLastError()
			if (err != ERROR_IO_PENDING) throw IOException("WinUsb_WritePipe failed: error $err")
			val wait = Kernel32.INSTANCE.WaitForSingleObject(ev, timeoutMs)
			if (wait != WAIT_OBJECT_0) {
				winusb.WinUsb_AbortPipe(iface, EP_OUT)
				winusb.WinUsb_ResetPipe(iface, EP_OUT)
				return false
			}
			val got = kernel32ext.GetOverlappedResult(file, ov, written, false)
			if (!got) return false
		}
		return written.value == data.size
	}
}
