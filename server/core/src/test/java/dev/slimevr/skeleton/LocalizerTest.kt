package dev.slimevr.skeleton.fkprocessors

import dev.slimevr.skeleton.BoneState
import dev.slimevr.skeleton.ComputedSkeleton
import dev.slimevr.skeleton.DEFAULT_SKELETON_STATE
import dev.slimevr.skeleton.ZERO_VELOCITY
import dev.slimevr.skeleton.bodyPartMap
import io.github.axisangles.ktmath.Quaternion
import io.github.axisangles.ktmath.Vector3
import solarxr_protocol.datatypes.BodyPart
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertNotNull
import kotlin.test.assertNull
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
	fun `zero velocity update stops residual integration when still`() {
		// Tiny acceleration and tiny velocity: the body is still, so velocity snaps to zero
		assertEquals(
			Vector3.ZERO,
			DeadReckoningLocalizer.computeNewVelocity(Vector3.ZERO, Vector3(0.1f, 0f, 0f), 0.01f),
		)
		// A real acceleration keeps integrating
		assertTrue(
			DeadReckoningLocalizer.computeNewVelocity(Vector3.ZERO, Vector3(1f, 0f, 0f), 0.01f).len() > 0f,
		)
		// A real velocity is not zeroed even with no acceleration
		assertTrue(
			DeadReckoningLocalizer.computeNewVelocity(Vector3(1f, 0f, 0f), Vector3.ZERO, 0.01f).len() > 0f,
		)
	}

	@Test
	fun `planted bone keeps its previous choice while still on the floor`() {
		val inputs = DEFAULT_SKELETON_STATE.boneInputs
		val fk: ComputedSkeleton = bodyPartMap()
		// Left has a higher acceleration than right, but both are on the floor
		fk[BodyPart.LEFT_LOWER_LEG] = bone(BodyPart.LEFT_LOWER_LEG, acceleration = Vector3(0f, 1f, 0f))
		fk[BodyPart.RIGHT_LOWER_LEG] = bone(BodyPart.RIGHT_LOWER_LEG, acceleration = Vector3(0f, 0.1f, 0f))

		// No previous bone: pick the one with the least acceleration
		assertEquals(BodyPart.RIGHT_LOWER_LEG, FloorLocalizer.getPlantedBone(inputs, fk))
		// Previous bone still touches the floor: keep following it
		assertEquals(BodyPart.LEFT_LOWER_LEG, FloorLocalizer.getPlantedBone(inputs, fk, BodyPart.LEFT_LOWER_LEG))

		// Previous bone leaves the floor: fall back to the one still planted
		fk[BodyPart.LEFT_LOWER_LEG] = bone(BodyPart.LEFT_LOWER_LEG, tailPosition = Vector3(0f, 0.5f, 0f))
		assertEquals(BodyPart.RIGHT_LOWER_LEG, FloorLocalizer.getPlantedBone(inputs, fk, BodyPart.LEFT_LOWER_LEG))

		// Nothing on the floor
		fk[BodyPart.RIGHT_LOWER_LEG] = bone(BodyPart.RIGHT_LOWER_LEG, tailPosition = Vector3(0f, 0.5f, 0f))
		assertNull(FloorLocalizer.getPlantedBone(inputs, fk, BodyPart.RIGHT_LOWER_LEG))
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
