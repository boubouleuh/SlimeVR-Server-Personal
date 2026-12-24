package dev.slimevr.skeleton.fkprocessors

import dev.slimevr.skeleton.BoneState
import dev.slimevr.skeleton.ComputedSkeleton
import dev.slimevr.skeleton.ZERO_VELOCITY
import dev.slimevr.skeleton.bodyPartMap
import io.github.axisangles.ktmath.Quaternion
import io.github.axisangles.ktmath.Vector3
import solarxr_protocol.datatypes.BodyPart
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertNotNull
import kotlin.test.assertTrue

class LocalizerTest {

	private fun bone(
		part: BodyPart,
		tailPosition: Vector3 = Vector3(0f, -0.4f, 0f),
		headPosition: Vector3 = Vector3.ZERO,
		acceleration: Vector3 = Vector3.ZERO,
	) = BoneState(
		parentBone = null,
		bodyPart = part,
		headOffset = Vector3.ZERO,
		offset = Vector3(0f, -0.4f, 0f),
		rotation = Quaternion.IDENTITY,
		acceleration = acceleration,
		headPosition = headPosition,
		tailPosition = tailPosition,
		velocity = ZERO_VELOCITY,
	)

	@Test
	fun `localizer delta time is clamped to a sane range`() {
		assertEquals(0f, clampLocalizerDeltaTime(-1f))
		assertEquals(0.005f, clampLocalizerDeltaTime(0.005f))
		assertEquals(LOCALIZER_MAX_DELTA_TIME, clampLocalizerDeltaTime(60f))
	}

	@Test
	fun `sitting detection ignores a degenerate knee bone`() {
		val fk: ComputedSkeleton = bodyPartMap()
		// Zero-length leg bones (head == tail), which previously produced NaN via unit()
		fk[BodyPart.LEFT_UPPER_LEG] = bone(BodyPart.LEFT_UPPER_LEG, tailPosition = Vector3.ZERO)
		fk[BodyPart.RIGHT_UPPER_LEG] = bone(BodyPart.RIGHT_UPPER_LEG, tailPosition = Vector3.ZERO)
		assertFalse(SittingLocalizer.isUserSitting(fk))

		// Knees pointing sideways: sitting
		fk[BodyPart.LEFT_UPPER_LEG] = bone(BodyPart.LEFT_UPPER_LEG, tailPosition = Vector3(1f, 0f, 0f))
		fk[BodyPart.RIGHT_UPPER_LEG] = bone(BodyPart.RIGHT_UPPER_LEG, tailPosition = Vector3(-1f, 0f, 0f))
		assertTrue(SittingLocalizer.isUserSitting(fk))

		// Standing: knees point down
		fk[BodyPart.LEFT_UPPER_LEG] = bone(BodyPart.LEFT_UPPER_LEG, tailPosition = Vector3(0f, -0.4f, 0f))
		fk[BodyPart.RIGHT_UPPER_LEG] = bone(BodyPart.RIGHT_UPPER_LEG, tailPosition = Vector3(0f, -0.4f, 0f))
		assertFalse(SittingLocalizer.isUserSitting(fk))
	}

	@Test
	fun `sitting detection handles missing leg bones`() {
		assertFalse(SittingLocalizer.isUserSitting(bodyPartMap()))
	}

	@Test
	fun `travel is the displacement from current to target`() {
		val travel = computeTravel(Vector3(1f, 2f, 3f), Vector3(4f, 6f, 8f))
		assertNotNull(travel)
		assertEquals(Vector3(3f, 4f, 5f), travel)
	}
}
