package dev.slimevr.desktop.tracking.trackers.rebocap

/**
 * Rebocap battery voltage handling, ported from the native core.
 *
 * `0x09/0x19` body[9..10] is a u16 LE voltage sample in mV (divide by 1000).
 * When flags body[7] bit 4 is set the native core passes that voltage through
 * a 101-entry compensation lookup (T1 -> T2, binary search at RVA 0x128fb0,
 * tables at RVA 0x26ddc10 / 0x26dda70 in rebocap_py.pyd). Percentage is then
 * derived from the resulting voltage; the exact native percentage-threshold
 * vector is not embedded here, so a standard LiPo OCV curve is used.
 */
object RebocapBattery {
	private val NORM_IN: FloatArray = floatArrayOf(
		3.199430f, 3.215810f, 3.230450f, 3.247600f, 3.281090f, 3.305520f, 3.354980f, 3.389430f,
		3.415070f, 3.435270f, 3.448660f, 3.458630f, 3.465370f, 3.472330f, 3.478700f, 3.485710f,
		3.493700f, 3.501250f, 3.509900f, 3.518130f, 3.524670f, 3.531950f, 3.538120f, 3.545000f,
		3.550110f, 3.557110f, 3.563120f, 3.568680f, 3.573490f, 3.579670f, 3.586000f, 3.589820f,
		3.595140f, 3.598670f, 3.603040f, 3.607150f, 3.611320f, 3.614490f, 3.617000f, 3.620790f,
		3.623140f, 3.626590f, 3.630380f, 3.633980f, 3.636630f, 3.639590f, 3.643720f, 3.646690f,
		3.650980f, 3.655170f, 3.659350f, 3.664050f, 3.668470f, 3.673600f, 3.677600f, 3.683840f,
		3.689780f, 3.696370f, 3.703600f, 3.711730f, 3.720350f, 3.730290f, 3.739910f, 3.748670f,
		3.757750f, 3.768100f, 3.776860f, 3.785650f, 3.795240f, 3.804370f, 3.813470f, 3.822030f,
		3.833000f, 3.841630f, 3.852030f, 3.860650f, 3.871040f, 3.880250f, 3.889000f, 3.899700f,
		3.909330f, 3.919990f, 3.929270f, 3.939580f, 3.950430f, 3.960010f, 3.971670f, 3.981750f,
		3.992160f, 4.003370f, 4.014780f, 4.025970f, 4.036620f, 4.048200f, 4.059050f, 4.071590f,
		4.082850f, 4.095670f, 4.108240f, 4.120370f, 4.121000f,
	)

	private val NORM_OUT: FloatArray = floatArrayOf(
		3.310000f, 3.320000f, 3.394000f, 3.448000f, 3.484000f, 3.506000f, 3.521000f, 3.534000f,
		3.547000f, 3.560000f, 3.574000f, 3.590000f, 3.607000f, 3.625000f, 3.642000f, 3.658000f,
		3.673000f, 3.687000f, 3.699000f, 3.710000f, 3.720000f, 3.729000f, 3.738000f, 3.746000f,
		3.754000f, 3.761000f, 3.767000f, 3.774000f, 3.779000f, 3.785000f, 3.790000f, 3.795000f,
		3.799000f, 3.803000f, 3.808000f, 3.812000f, 3.816000f, 3.820000f, 3.825000f, 3.829000f,
		3.833000f, 3.837000f, 3.841000f, 3.845000f, 3.849000f, 3.853000f, 3.857000f, 3.861000f,
		3.864000f, 3.868000f, 3.872000f, 3.876000f, 3.880000f, 3.885000f, 3.889000f, 3.894000f,
		3.900000f, 3.906000f, 3.913000f, 3.920000f, 3.927000f, 3.935000f, 3.942000f, 3.950000f,
		3.957000f, 3.964000f, 3.970000f, 3.975000f, 3.981000f, 3.986000f, 3.991000f, 3.995000f,
		3.999000f, 4.004000f, 4.007000f, 4.011000f, 4.014000f, 4.017000f, 4.020000f, 4.023000f,
		4.026000f, 4.028000f, 4.031000f, 4.033000f, 4.036000f, 4.038000f, 4.040000f, 4.042000f,
		4.044000f, 4.046000f, 4.049000f, 4.051000f, 4.054000f, 4.056000f, 4.060000f, 4.063000f,
		4.068000f, 4.073000f, 4.079000f, 4.087000f, 4.095000f,
	)

	/** Native voltage normalization (only applied when status flag bit 4 is set). */
	fun normalizeVoltage(v: Float): Float {
		var lo = 0
		var hi = 100
		while (true) {
			val mid = ((hi - lo) / 2) + lo
			if (NORM_IN[mid] < v) {
				if (mid == 100) return NORM_OUT[mid]
				lo = mid + 1
				if (NORM_IN[lo] >= v) return NORM_OUT[mid]
			} else {
				hi = mid - 1
			}
			if (lo > hi) return NORM_OUT[0]
		}
	}

	// Standard single-cell LiPo open-circuit voltage curve (volts -> percent).
	private val OCV = floatArrayOf(
		4.20f, 4.15f, 4.10f, 4.05f, 4.00f, 3.95f, 3.90f, 3.85f,
		3.80f, 3.75f, 3.70f, 3.65f, 3.60f, 3.50f, 3.40f, 3.30f,
	)
	private val PCT = floatArrayOf(
		100f, 95f, 90f, 85f, 80f, 70f, 60f, 50f,
		40f, 30f, 20f, 15f, 10f, 5f, 2f, 0f,
	)

	fun voltageToPercent(voltage: Float): Float {
		if (!voltage.isFinite() || voltage <= 0f) return 0f
		if (voltage >= OCV[0]) return 100f
		if (voltage <= OCV[OCV.size - 1]) return 0f
		for (i in 0 until OCV.size - 1) {
			if (voltage <= OCV[i] && voltage >= OCV[i + 1]) {
				val span = OCV[i] - OCV[i + 1]
				val f = if (span > 0f) (OCV[i] - voltage) / span else 0f
				return (PCT[i] + (PCT[i + 1] - PCT[i]) * f).coerceIn(0f, 100f)
			}
		}
		return 0f
	}
}
