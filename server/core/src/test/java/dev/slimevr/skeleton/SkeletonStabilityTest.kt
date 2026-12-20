package dev.slimevr.skeleton

import dev.slimevr.buildTestSettings
import dev.slimevr.config.Settings
import dev.slimevr.skeleton.computedprocessors.BoneSample
import dev.slimevr.skeleton.computedprocessors.computeVelocity
import dev.slimevr.skeleton.inputprocessors.ArmsInputProcessor
import dev.slimevr.skeleton.inputprocessors.ConstraintInputProcessor
import dev.slimevr.skeleton.inputprocessors.DirectLinkInputProcessor
import dev.slimevr.skeleton.inputprocessors.FallbackInputProcessor
import dev.slimevr.skeleton.inputprocessors.FingersInputProcessor
import dev.slimevr.skeleton.inputprocessors.HeadPositionFallbackInputProcessor
import dev.slimevr.skeleton.inputprocessors.NeckInputProcessor
import dev.slimevr.skeleton.inputprocessors.SpineInputProcessor
import dev.slimevr.skeleton.inputprocessors.ToesInputProcessor
import dev.slimevr.tracker.Tracker
import dev.slimevr.tracker.behaviours.skeletonBonePosition
import io.github.axisangles.ktmath.Quaternion
import io.github.axisangles.ktmath.Vector3
import kotlinx.coroutines.test.runTest
import solarxr_protocol.datatypes.BodyPart
import solarxr_protocol.datatypes.DeviceOrigin
import kotlin.math.PI
import kotlin.math.abs
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertTrue

private val HEIGHT = DEFAULT_HEIGHT
private val DEG = (PI / 180.0).toFloat()

private val USER_LEG_PARTS = listOf(
	BodyPart.LEFT_UPPER_LEG,
	BodyPart.RIGHT_UPPER_LEG,
	BodyPart.LEFT_LOWER_LEG,
	BodyPart.RIGHT_LOWER_LEG,
	BodyPart.LEFT_FOOT,
	BodyPart.RIGHT_FOOT,
)

private val BODY_PARTS_CHECKED = listOf(
	BodyPart.NECK,
	BodyPart.UPPER_CHEST,
	BodyPart.LOWER_CHEST,
	BodyPart.UPPER_WAIST,
	BodyPart.LOWER_WAIST,
	BodyPart.HIP,
	BodyPart.LEFT_UPPER_LEG,
	BodyPart.RIGHT_UPPER_LEG,
	BodyPart.LEFT_LOWER_LEG,
	BodyPart.RIGHT_LOWER_LEG,
	BodyPart.LEFT_FOOT,
	BodyPart.RIGHT_FOOT,
)

private fun InputSkeleton.setTracker(
	part: BodyPart,
	rotation: Quaternion = Quaternion.IDENTITY,
	position: Vector3? = null,
	activateRotation: Boolean = true,
) {
	val bone = this[part] ?: error("Missing bone input for $part")
	this[part] = bone.copy(
		rotation = rotation,
		position = position,
		isRotationActive = activateRotation,
		isPositionActive = position != null,
	)
}

/** Represents the user's setup: chest, hip, thighs, ankles, feet, upper arms + positional HMD. */
private fun userSetupInputs(): InputSkeleton {
	val inputs = BodyPartMap(DEFAULT_SKELETON_STATE.boneInputs)
	inputs.setTracker(BodyPart.HEAD, position = Vector3(0f, HEIGHT, 0f))
	inputs.setTracker(BodyPart.UPPER_CHEST)
	inputs.setTracker(BodyPart.HIP)
	USER_LEG_PARTS.forEach { inputs.setTracker(it) }
	inputs.setTracker(BodyPart.LEFT_UPPER_ARM)
	inputs.setTracker(BodyPart.RIGHT_UPPER_ARM)
	return inputs
}

private fun runPipeline(inputs: InputSkeleton, settings: Settings): ComputedSkeleton {
	val mutable = BodyPartMap(inputs)
	val processors = listOf(
		HeadPositionFallbackInputProcessor(),
		FallbackInputProcessor(),
		SpineInputProcessor(settings),
		NeckInputProcessor(),
		DirectLinkInputProcessor(),
		ArmsInputProcessor(),
		FingersInputProcessor(),
		ToesInputProcessor(),
		ConstraintInputProcessor(settings),
	)
	for (processor in processors) processor.process(mutable, HEIGHT)
	val computed: ComputedSkeleton = bodyPartMap()
	buildBones(computed, mutable)
	return computed
}

private fun assertVecClose(expected: Vector3, actual: Vector3, tolerance: Float = 1e-4f, message: String = "") {
	assertTrue((expected - actual).len() <= tolerance, "$message expected=$expected actual=$actual")
}

private fun Quaternion.isFiniteUnit(): Boolean = w.isFinite() && x.isFinite() && y.isFinite() && z.isFinite() && abs(len() - 1f) < 1e-3f

private fun Vector3.isFiniteVector(): Boolean = x.isFinite() && y.isFinite() && z.isFinite()

class SkeletonStabilityTest {

	@Test
	fun `head rotation does not move the body`() = runTest {
		val settings = buildTestSettings(backgroundScope)
		val base = runPipeline(userSetupInputs(), settings)

		val headRotations = listOf(
			Quaternion.rotationAroundXAxis(60f * DEG),
			Quaternion.rotationAroundXAxis(-60f * DEG),
			Quaternion.rotationAroundYAxis(80f * DEG),
			Quaternion.rotationAroundYAxis(-80f * DEG),
			Quaternion.rotationAroundZAxis(60f * DEG),
			Quaternion.rotationAroundZAxis(-60f * DEG),
			Quaternion.rotationAroundXAxis(-30f * DEG) * Quaternion.rotationAroundYAxis(45f * DEG) * Quaternion.rotationAroundZAxis(25f * DEG),
		)

		for (headRotation in headRotations) {
			val inputs = userSetupInputs()
			inputs.setTracker(BodyPart.HEAD, rotation = headRotation, position = Vector3(0f, HEIGHT, 0f))
			val computed = runPipeline(inputs, settings)
			for (part in BODY_PARTS_CHECKED) {
				val expected = base[part]!!
				val actual = computed[part]!!
				assertVecClose(expected.headPosition, actual.headPosition, message = "$part head moved for $headRotation")
				assertVecClose(expected.tailPosition, actual.tailPosition, message = "$part tail moved for $headRotation")
			}
		}
	}

	@Test
	fun `HMD offset rotation does not leak into the skeleton root`() {
		val headState = Tracker.DEFAULT_STATE.copy(
			bodyPart = BodyPart.HEAD,
			intendedBodyPart = BodyPart.HEAD,
			origin = DeviceOrigin.DRIVER,
			rawPosition = Vector3(0f, HEIGHT, 0f),
			rawRotation = Quaternion.rotationAroundXAxis(45f * DEG),
		)
		assertEquals(headState.rawPosition, headState.skeletonBonePosition(BodyPart.HEAD))

		val handState = headState.copy(
			bodyPart = BodyPart.LEFT_HAND,
			intendedBodyPart = BodyPart.LEFT_HAND,
			rawPosition = Vector3(0.2f, 1f, 0.3f),
			position = Vector3(0.25f, 1.05f, 0.3f),
		)
		assertEquals(handState.position, handState.skeletonBonePosition(BodyPart.LEFT_HAND))
	}

	@Test
	fun `active spine bones keep their measured rotation`() = runTest {
		val settings = buildTestSettings(backgroundScope)
		val inputs = userSetupInputs()
		val chestRotation = Quaternion.rotationAroundXAxis(-30f * DEG)
		val hipRotation = Quaternion.rotationAroundZAxis(12f * DEG)
		inputs.setTracker(BodyPart.UPPER_CHEST, chestRotation)
		inputs.setTracker(BodyPart.HIP, hipRotation)

		val computed = runPipeline(inputs, settings)
		assertTrue(computed[BodyPart.UPPER_CHEST]!!.rotation.angleToR(chestRotation) < 1e-4f, "chest rotation was modified")
		assertTrue(computed[BodyPart.HIP]!!.rotation.angleToR(hipRotation) < 1e-4f, "hip rotation was modified")
		// The untracked spine bones in between are still imputed, finite and unit length
		for (part in listOf(BodyPart.LOWER_CHEST, BodyPart.UPPER_WAIST, BodyPart.LOWER_WAIST)) {
			val bone = computed[part]!!
			assertTrue(bone.rotation.isFiniteUnit(), "$part rotation is not a finite unit quaternion")
			assertTrue(bone.headPosition.isFiniteVector() && bone.tailPosition.isFiniteVector(), "$part position is not finite")
		}
	}

	@Test
	fun `spine imputation tolerates opposite quaternion polarity on the thighs`() = runTest {
		val settings = buildTestSettings(backgroundScope)
		val inputs = userSetupInputs()
		// Chest and waist trackers inactive: UPPER_CHEST is imputed from HIP and UPPER_LEGS
		inputs.setTracker(BodyPart.UPPER_CHEST, activateRotation = false)
		inputs.setTracker(BodyPart.UPPER_WAIST, activateRotation = false)
		inputs.setTracker(BodyPart.LOWER_WAIST, activateRotation = false)
		val thighRotation = Quaternion.rotationAroundXAxis(40f * DEG)
		inputs.setTracker(BodyPart.LEFT_UPPER_LEG, thighRotation)
		inputs.setTracker(BodyPart.RIGHT_UPPER_LEG, -thighRotation)

		val computed = runPipeline(inputs, settings)
		for (part in listOf(BodyPart.UPPER_CHEST, BodyPart.LOWER_CHEST)) {
			val bone = computed[part]!!
			assertTrue(bone.rotation.isFiniteUnit(), "$part rotation is not finite/unit: ${bone.rotation}")
			assertTrue(bone.headPosition.isFiniteVector() && bone.tailPosition.isFiniteVector(), "$part position is not finite")
		}
	}

	@Test
	fun `spine imputation survives a 180 degree yaw between chest and hip`() = runTest {
		val settings = buildTestSettings(backgroundScope)
		val inputs = userSetupInputs()
		inputs.setTracker(BodyPart.UPPER_CHEST, Quaternion.IDENTITY)
		inputs.setTracker(BodyPart.HIP, Quaternion.rotationAroundYAxis(PI.toFloat()))

		val computed = runPipeline(inputs, settings)
		for (part in BODY_PARTS_CHECKED) {
			val bone = computed[part]!!
			assertTrue(bone.rotation.isFiniteUnit(), "$part rotation is not finite/unit: ${bone.rotation}")
			assertTrue(bone.headPosition.isFiniteVector() && bone.tailPosition.isFiniteVector(), "$part position is not finite")
		}
	}

	@Test
	fun `angular velocity is the world space rotation delta`() {
		val previous = Quaternion.rotationAroundZAxis(90f * DEG)
		val localDeltaAngle = 0.1f
		val current = Quaternion.rotationAroundZAxis(90f * DEG) * Quaternion.rotationAroundXAxis(localDeltaAngle)
		val dt = 0.1f

		val velocity = computeVelocity(
			BoneSample(current, Vector3.ZERO),
			BoneSample(previous, Vector3.ZERO),
			dt,
		)
		// The local X rotation happens after a 90° Z yaw, so in world space it is a rotation around Y
		assertVecClose(
			Vector3(0f, localDeltaAngle / dt, 0f),
			velocity.angular,
			tolerance = 1e-3f,
			message = "angular velocity is in the wrong frame",
		)
	}

	@Test
	fun `angular velocity takes the shortest path across quaternion signs`() {
		val previous = Quaternion.rotationAroundXAxis(170f * DEG)
		val current = Quaternion.rotationAroundXAxis(-170f * DEG)
		val dt = 0.1f
		val velocity = computeVelocity(
			BoneSample(current, Vector3.ZERO),
			BoneSample(previous, Vector3.ZERO),
			dt,
		)
		val expectedMagnitude = (20f * DEG) / dt
		assertTrue(
			abs(velocity.angular.len() - expectedMagnitude) < 1e-2f,
			"expected ~$expectedMagnitude rad/s, got ${velocity.angular}",
		)
	}
}
