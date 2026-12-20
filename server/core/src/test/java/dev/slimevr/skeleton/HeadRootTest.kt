package dev.slimevr.skeleton

import dev.slimevr.buildTestSettings
import dev.slimevr.config.Settings
import dev.slimevr.skeleton.inputprocessors.ArmsInputProcessor
import dev.slimevr.skeleton.inputprocessors.ConstraintInputProcessor
import dev.slimevr.skeleton.inputprocessors.DirectLinkInputProcessor
import dev.slimevr.skeleton.inputprocessors.FallbackInputProcessor
import dev.slimevr.skeleton.inputprocessors.FingersInputProcessor
import dev.slimevr.skeleton.inputprocessors.HeadPositionFallbackInputProcessor
import dev.slimevr.skeleton.inputprocessors.HeadRootProcessor
import dev.slimevr.skeleton.inputprocessors.NeckInputProcessor
import dev.slimevr.skeleton.inputprocessors.SpineInputProcessor
import dev.slimevr.skeleton.inputprocessors.ToesInputProcessor
import io.github.axisangles.ktmath.Quaternion
import io.github.axisangles.ktmath.Vector3
import kotlinx.coroutines.test.runTest
import solarxr_protocol.datatypes.BodyPart
import kotlin.math.PI
import kotlin.test.Test
import kotlin.test.assertTrue

private val DEG = (PI / 180.0).toFloat()

private val LEG_PARTS = listOf(
	BodyPart.LEFT_UPPER_LEG,
	BodyPart.RIGHT_UPPER_LEG,
	BodyPart.LEFT_LOWER_LEG,
	BodyPart.RIGHT_LOWER_LEG,
	BodyPart.LEFT_FOOT,
	BodyPart.RIGHT_FOOT,
)

private val BODY_PARTS = listOf(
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

// The HMD sits above and in front of the neck; the neck is the fixed pivot the head rotates
// around. The body hangs from the neck, so this offset lets the test reproduce the arc the HMD
// describes when the head rotates.
private val HMD_FROM_NECK = Vector3(0f, 0.08f, -0.10f)

private fun InputSkeleton.setTracker(part: BodyPart, rotation: Quaternion = Quaternion.IDENTITY, position: Vector3? = null) {
	val bone = this[part] ?: error("Missing bone input for $part")
	this[part] = bone.copy(rotation = rotation, position = position, isRotationActive = true, isPositionActive = position != null)
}

private class HeadRootPipeline(settings: Settings) {
	private val headRoot = HeadRootProcessor(settings)
	private val otherProcessors = listOf(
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

	fun step(headRotation: Quaternion, headTranslation: Vector3): ComputedSkeleton {
		val inputs = BodyPartMap(DEFAULT_SKELETON_STATE.boneInputs)
		// Body trackers standing straight
		inputs.setTracker(BodyPart.UPPER_CHEST)
		inputs.setTracker(BodyPart.HIP)
		LEG_PARTS.forEach { inputs.setTracker(it) }
		inputs.setTracker(BodyPart.LEFT_UPPER_ARM)
		inputs.setTracker(BodyPart.RIGHT_UPPER_ARM)
		// HMD arcs around the neck (origin) plus any translation
		val hmd = headTranslation + headRotation.sandwich(HMD_FROM_NECK)
		inputs.setTracker(BodyPart.HEAD, rotation = headRotation, position = hmd)

		headRoot.process(inputs, DEFAULT_HEIGHT)
		for (processor in otherProcessors) processor.process(inputs, DEFAULT_HEIGHT)
		val computed: ComputedSkeleton = bodyPartMap()
		buildBones(computed, inputs)
		return computed
	}
}

private fun assertPartStable(baseline: ComputedSkeleton, computed: ComputedSkeleton, tolerance: Float, message: String) {
	for (part in BODY_PARTS) {
		val expected = baseline[part]!!
		val actual = computed[part]!!
		assertTrue((expected.headPosition - actual.headPosition).len() <= tolerance, "$message $part moved ${expected.headPosition} -> ${actual.headPosition}")
	}
}

class HeadRootTest {

	@Test
	fun `head rotation does not move the body`() = runTest {
		val pipeline = HeadRootPipeline(buildTestSettings(backgroundScope))
		val baseline = pipeline.step(Quaternion.IDENTITY, Vector3.ZERO)

		val rotations = listOf(
			Quaternion.rotationAroundXAxis(55f * DEG),
			Quaternion.rotationAroundXAxis(-55f * DEG),
			Quaternion.rotationAroundYAxis(80f * DEG),
			Quaternion.rotationAroundYAxis(-80f * DEG),
			Quaternion.rotationAroundZAxis(45f * DEG),
			Quaternion.rotationAroundZAxis(-45f * DEG),
			Quaternion.rotationAroundXAxis(-40f * DEG) * Quaternion.rotationAroundYAxis(50f * DEG) * Quaternion.rotationAroundZAxis(25f * DEG),
		)
		for (rotation in rotations) {
			val computed = pipeline.step(rotation, Vector3.ZERO)
			// The neck-pivot compensation isn't exact (the head also flexes its neck), so allow a
			// few centimetres; the important thing is the body no longer follows the HMD arc.
			assertPartStable(baseline, computed, 0.04f, "rotation=$rotation")
		}
	}

	@Test
	fun `walking translation moves the body`() = runTest {
		val pipeline = HeadRootPipeline(buildTestSettings(backgroundScope))
		val baseline = pipeline.step(Quaternion.IDENTITY, Vector3.ZERO)
		val translation = Vector3(0.5f, 0f, -0.3f)
		val walked = pipeline.step(Quaternion.IDENTITY, translation)
		for (part in BODY_PARTS) {
			val expected = baseline[part]!!.headPosition + translation
			val actual = walked[part]!!.headPosition
			assertTrue((expected - actual).len() <= 0.02f, "$part did not follow walking translation: $actual vs $expected")
		}
	}

	@Test
	fun `head rotation does not accumulate offset`() = runTest {
		val pipeline = HeadRootPipeline(buildTestSettings(backgroundScope))
		val baseline = pipeline.step(Quaternion.IDENTITY, Vector3.ZERO)
		// Nod down, tilt, turn, then return to neutral.
		for (rotation in listOf(
			Quaternion.rotationAroundXAxis(-50f * DEG),
			Quaternion.rotationAroundZAxis(40f * DEG),
			Quaternion.rotationAroundYAxis(70f * DEG),
			Quaternion.IDENTITY,
		)) {
			pipeline.step(rotation, Vector3.ZERO)
		}
		val back = pipeline.step(Quaternion.IDENTITY, Vector3.ZERO)
		assertPartStable(baseline, back, 0.01f, "offset accumulated after head rotation loop")
	}
}
