package dev.slimevr.stayaligned

import dev.slimevr.math.angle.Angle
import dev.slimevr.tracker.stayaligned.StayAlignedDefaults
import dev.slimevr.tracker.stayaligned.estimateYawDriftRate
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertTrue

class DriftRateEstimateTest {

	@Test
	fun `first estimate is the measured absolute rate`() {
		// 0.006 deg over 20ms is 0.3 deg/s
		val estimate = estimateYawDriftRate(
			previousEstimate = null,
			deltaYaw = Angle.ofDeg(0.006f),
			deltaTime = 0.02f,
		)
		assertEquals(0.3f, estimate.toDeg(), 1e-3f)
	}

	@Test
	fun `sign of the yaw change does not matter`() {
		val positive = estimateYawDriftRate(null, Angle.ofDeg(0.006f), 0.02f)
		val negative = estimateYawDriftRate(null, Angle.ofDeg(-0.006f), 0.02f)
		assertEquals(positive.toDeg(), negative.toDeg(), 1e-3f)
	}

	@Test
	fun `zero delta time keeps the previous estimate`() {
		val previous = Angle.ofDeg(0.25f)
		assertEquals(previous, estimateYawDriftRate(previous, Angle.ofDeg(10f), 0f))
		assertEquals(Angle.ZERO, estimateYawDriftRate(null, Angle.ofDeg(10f), 0f))
	}

	@Test
	fun `estimate converges towards a constant measured rate`() {
		var estimate: Angle? = null
		// 0.3 deg/s, sampled every 20ms for 10s
		repeat(500) {
			estimate = estimateYawDriftRate(estimate, Angle.ofDeg(0.006f), 0.02f)
		}
		assertTrue(estimate != null)
		assertEquals(0.3f, estimate!!.toDeg(), 0.02f)
	}

	@Test
	fun `estimate is capped`() {
		val huge = estimateYawDriftRate(null, Angle.ofDeg(90f), 0.02f)
		assertTrue(huge <= StayAlignedDefaults.MAX_LEARNED_YAW_CORRECTION)
	}
}
