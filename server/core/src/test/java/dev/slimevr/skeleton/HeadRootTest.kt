package dev.slimevr.skeleton

import dev.slimevr.buildTestSettings
import dev.slimevr.config.Settings
import dev.slimevr.skeleton.inputprocessors.ArmsInputProcessor
import dev.slimevr.skeleton.inputprocessors.ConstraintInputProcessor
import dev.slimevr.skeleton.inputprocessors.DEFAULT_HEAD_BONE_OFFSET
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
import kotlin.math.abs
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

// The neck bone itself rotates and moves the head with it; everything from the upper chest down
// is the body that must stay anchored.
private val BODY_PARTS = listOf(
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

private class HeadRootPipeline(
	settings: Settings,
	private val headBoneOffset: () -> Vector3 = { DEFAULT_HEAD_BONE_OFFSET },
) {
	private val headRoot = HeadRootProcessor(settings, headBoneOffset)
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

	fun step(
		headRotation: Quaternion,
		headTranslation: Vector3 = Vector3.ZERO,
		bodyRotation: Quaternion = Quaternion.IDENTITY,
		chestRotation: Quaternion = bodyRotation,
	): ComputedSkeleton {
		val inputs = BodyPartMap(DEFAULT_SKELETON_STATE.boneInputs)
		// Body trackers with the given torso rotation (standing straight by default)
		inputs.setTracker(BodyPart.UPPER_CHEST, chestRotation)
		inputs.setTracker(BodyPart.HIP, bodyRotation)
		LEG_PARTS.forEach { inputs.setTracker(it) }
		inputs.setTracker(BodyPart.LEFT_UPPER_ARM)
		inputs.setTracker(BodyPart.RIGHT_UPPER_ARM)
		// HMD arcs around the neck (origin) plus any translation; the head bone position adds the
		// configured head bone offset, as the tracker module does
		val hmd = headTranslation + headRotation.sandwich(HMD_FROM_NECK)
		inputs.setTracker(BodyPart.HEAD, rotation = headRotation, position = hmd + headRotation.sandwich(headBoneOffset()))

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

	@Test
	fun `lying down keeps the torso at the neck instead of floating under the HMD`() = runTest {
		val pipeline = HeadRootPipeline(buildTestSettings(backgroundScope))
		// A full reset while standing must not leave a world-fixed offset behind.
		pipeline.step(Quaternion.IDENTITY, Vector3.ZERO)
		val lying = Quaternion.rotationAroundXAxis(90f * DEG)
		val computed = pipeline.step(lying, bodyRotation = lying)
		val chest = computed[BodyPart.UPPER_CHEST]!!
		val hip = computed[BodyPart.HIP]!!
		// Neck joint at the origin: the torso lies in the y=0 plane and extends toward the feet.
		assertTrue(abs(chest.headPosition.y) <= 0.02f, "chest lifted off the body plane: ${chest.headPosition}")
		assertTrue(abs(hip.headPosition.y) <= 0.02f, "hip lifted off the body plane: ${hip.headPosition}")
		assertTrue(chest.headPosition.z < 0f && hip.headPosition.z < -0.4f, "torso should extend toward the feet: chest=${chest.headPosition} hip=${hip.headPosition}")

		// Turning the head while lying does not move the body.
		val turnedHead = lying * Quaternion.rotationAroundYAxis(40f * DEG) * Quaternion.rotationAroundXAxis(-20f * DEG)
		val turned = pipeline.step(turnedHead, bodyRotation = lying)
		for (part in BODY_PARTS) {
			val moved = (computed[part]!!.headPosition - turned[part]!!.headPosition).len()
			assertTrue(moved <= 0.001f, "$part moved $moved when the head turned while lying")
		}
	}

	@Test
	fun `neck follows the head rotation when no neck tracker is present`() = runTest {
		val settings = buildTestSettings(backgroundScope)
		val pipeline = HeadRootPipeline(settings)
		val baseline = pipeline.step(Quaternion.IDENTITY)
		for (rotation in listOf(
			Quaternion.rotationAroundXAxis(40f * DEG),
			Quaternion.rotationAroundXAxis(-40f * DEG),
			Quaternion.rotationAroundYAxis(50f * DEG),
		)) {
			val computed = pipeline.step(rotation)
			val chest = computed[BodyPart.UPPER_CHEST]!!.rotation
			val neck = computed[BodyPart.NECK]!!.rotation
			val angle = 2.0 * kotlin.math.acos(kotlin.math.abs(chest.dot(neck)).coerceIn(0f, 1f).toDouble())
			assertTrue(angle > 10.0 * DEG, "neck stayed aligned with the chest for head rotation $rotation")
			val baselineNeck = baseline[BodyPart.NECK]!!.rotation
			assertTrue(neck.angleToR(baselineNeck) > 10f * DEG, "neck did not move for head rotation $rotation")
		}
	}

	@Test
	fun `bending forward with a pitched head does not lift the body`() = runTest {
		val settings = buildTestSettings(backgroundScope)
		// The configured head bone offset used by the user's HMD tracker.
		val pipeline = HeadRootPipeline(settings) { Vector3(0f, 0.1f, 0.1f) }
		val standing = pipeline.step(Quaternion.IDENTITY)
		val bend = Quaternion.rotationAroundXAxis(-80f * DEG)
		val headAligned = pipeline.step(bend, bodyRotation = Quaternion.IDENTITY, chestRotation = bend)
		val pitchedDown = bend * Quaternion.rotationAroundXAxis(-30f * DEG)
		val headPitched = pipeline.step(pitchedDown, bodyRotation = Quaternion.IDENTITY, chestRotation = bend)

		for (part in BODY_PARTS) {
			val expected = headAligned[part]!!
			val actual = headPitched[part]!!
			assertTrue(
				(expected.headPosition - actual.headPosition).len() <= 0.001f,
				"$part moved when the head pitched down during a forward bend: ${expected.headPosition} -> ${actual.headPosition}",
			)
		}
		assertTrue(
			headPitched[BodyPart.HEAD]!!.headPosition.y <= standing[BodyPart.HEAD]!!.headPosition.y + 0.001f,
			"head root rose while bending forward: standing ${standing[BodyPart.HEAD]!!.headPosition} -> bent ${headPitched[BodyPart.HEAD]!!.headPosition}",
		)
	}

	@Test
	fun `head bone offset sets the head origin`() = runTest {
		val settings = buildTestSettings(backgroundScope)
		val offset = Vector3(0f, 0.1f, 0.1f)
		val pipeline = HeadRootPipeline(settings) { offset }
		val translation = Vector3(0.2f, 0f, -0.1f)

		// Standing: the HEAD bone sits at the configured offset from the HMD.
		val standing = pipeline.step(Quaternion.IDENTITY, translation)
		val hmd = translation + HMD_FROM_NECK
		val standingError = (standing[BodyPart.HEAD]!!.headPosition - (hmd + offset)).len()
		assertTrue(standingError <= 0.001f, "standing head origin is off by $standingError")

		// Lying: the offset follows the body, not the world.
		val lying = Quaternion.rotationAroundXAxis(90f * DEG)
		val custom = pipeline.step(lying, bodyRotation = lying)
		val default = HeadRootPipeline(settings).step(lying, bodyRotation = lying)
		val extra = offset - DEFAULT_HEAD_BONE_OFFSET
		val expected = default[BodyPart.HEAD]!!.headPosition + lying.sandwich(extra)
		val lyingError = (custom[BodyPart.HEAD]!!.headPosition - expected).len()
		assertTrue(lyingError <= 0.001f, "lying head origin is off by $lyingError")
	}
}
