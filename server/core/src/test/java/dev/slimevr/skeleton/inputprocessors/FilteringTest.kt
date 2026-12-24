package dev.slimevr.skeleton.inputprocessors

import com.jme3.math.FastMath
import dev.slimevr.math.angle.Angle
import io.github.axisangles.ktmath.Quaternion
import kotlin.math.log
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.time.Duration.Companion.milliseconds
import kotlin.time.Duration.Companion.seconds

class FilteringTest {

	private val oneDegree = Quaternion.rotationAroundXAxis(1f * FastMath.DEG_TO_RAD)

	@Test
	fun `prediction gain is capped when two poses arrive very close together`() {
		// 7.5ms of prediction over a 0.1ms pose interval would be a 75x gain on the last delta.
		// Clamped to 3x, so the predicted pose leads the target by 3 degrees, not 75.
		val predicted = computePredictedRotation(
			previousRotation = Quaternion.IDENTITY,
			previousPredictedRotation = null,
			targetRotation = oneDegree,
			predictionTime = 7.5.milliseconds,
			poseTimeDelta = 0.1.milliseconds,
		)
		assertEquals(3f, Angle.absBetween(predicted, oneDegree).toDeg(), 0.05f)
	}

	@Test
	fun `prediction gain is unchanged at normal tracker rates`() {
		// 100Hz, 7.5ms prediction: 0.75 of the last 1 degree delta
		val predicted = computePredictedRotation(
			previousRotation = Quaternion.IDENTITY,
			previousPredictedRotation = null,
			targetRotation = oneDegree,
			predictionTime = 7.5.milliseconds,
			poseTimeDelta = 10.milliseconds,
		)
		assertEquals(0.75f, Angle.absBetween(predicted, oneDegree).toDeg(), 0.05f)
	}

	@Test
	fun `prediction without a previous pose returns the target`() {
		val predicted = computePredictedRotation(
			previousRotation = null,
			previousPredictedRotation = null,
			targetRotation = oneDegree,
			predictionTime = 7.5.milliseconds,
			poseTimeDelta = 10.milliseconds,
		)
		assertEquals(oneDegree, predicted)
	}

	@Test
	fun `extrapolation is capped on long packet loss`() {
		// 1s late on a 10ms interval, the log extrapolation would have reached 5x with base 3
		assertEquals(2.0f, computeInterpolationRatio(1.seconds, 10.milliseconds, 3.0), 1e-4f)
		assertEquals(2.0f, computeInterpolationRatio(1.seconds, 10.milliseconds, 7.0), 1e-4f)
	}

	@Test
	fun `extrapolation is unchanged for short lateness`() {
		// Ahead of schedule: pure interpolation towards the next pose
		assertEquals(0.5f, computeInterpolationRatio(5.milliseconds, 10.milliseconds, 3.0), 1e-4f)
		// Slightly late: 1 + log_3(2)
		val slightLateness = computeInterpolationRatio(20.milliseconds, 10.milliseconds, 3.0)
		assertEquals((1.0 + log(2.0, 3.0)).toFloat(), slightLateness, 1e-4f)
		// Very late: capped
		assertEquals(2.0f, computeInterpolationRatio(50.milliseconds, 10.milliseconds, 3.0), 1e-4f)
	}
}
