package dev.slimevr.autobone

import dev.slimevr.skeleton.BONE_SPECS
import dev.slimevr.skeleton.BodyPartMap
import dev.slimevr.skeleton.DEFAULT_SKELETON_STATE
import dev.slimevr.skeleton.bodyPartMap
import dev.slimevr.skeleton.computeDefaultProportionsByBone
import io.github.axisangles.ktmath.Quaternion
import io.github.axisangles.ktmath.Vector3
import kotlinx.coroutines.test.runTest
import solarxr_protocol.datatypes.BodyPart
import solarxr_protocol.rpc.SkeletonBone
import kotlin.math.min
import kotlin.random.Random
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFailsWith
import kotlin.test.assertNotNull
import kotlin.test.assertNull
import kotlin.test.assertTrue

private const val HEIGHT = 1.6f

private val ORDERED_CHAIN_PARTS = listOf(
	BodyPart.NECK,
	BodyPart.UPPER_CHEST,
	BodyPart.LOWER_CHEST,
	BodyPart.UPPER_WAIST,
	BodyPart.LOWER_WAIST,
	BodyPart.HIP,
	BodyPart.LEFT_UPPER_LEG,
	BodyPart.LEFT_LOWER_LEG,
	BodyPart.RIGHT_UPPER_LEG,
	BodyPart.RIGHT_LOWER_LEG,
)

private val PARENTS = mapOf(
	BodyPart.NECK to BodyPart.HEAD,
	BodyPart.UPPER_CHEST to BodyPart.NECK,
	BodyPart.LOWER_CHEST to BodyPart.UPPER_CHEST,
	BodyPart.UPPER_WAIST to BodyPart.LOWER_CHEST,
	BodyPart.LOWER_WAIST to BodyPart.UPPER_WAIST,
	BodyPart.HIP to BodyPart.LOWER_WAIST,
	BodyPart.LEFT_UPPER_LEG to BodyPart.HIP,
	BodyPart.LEFT_LOWER_LEG to BodyPart.LEFT_UPPER_LEG,
	BodyPart.RIGHT_UPPER_LEG to BodyPart.HIP,
	BodyPart.RIGHT_LOWER_LEG to BodyPart.RIGHT_UPPER_LEG,
)

private fun defaultLengths(): Map<SkeletonBone, Float> = computeDefaultProportionsByBone(HEIGHT).mapKeys { SkeletonBone.valueOf(it.key) }

/** Default proportions with each adjustable bone moved away from the anthropometric prior. */
private fun perturbedTruth(): Map<SkeletonBone, Float> {
	val base = defaultLengths().toMutableMap()
	val factors = mapOf(
		SkeletonBone.NECK to 1.12f,
		SkeletonBone.UPPER_CHEST to 0.93f,
		SkeletonBone.LOWER_CHEST to 1.08f,
		SkeletonBone.UPPER_WAIST to 0.95f,
		SkeletonBone.LOWER_WAIST to 1.10f,
		SkeletonBone.HIP to 1.15f,
		SkeletonBone.HIPS_WIDTH to 1.10f,
		SkeletonBone.UPPER_LEG to 1.06f,
		SkeletonBone.LOWER_LEG to 0.96f,
	)
	for ((bone, factor) in factors) base[bone] = base.getValue(bone) * factor
	return base
}

private fun identityPose(): Map<BodyPart, Quaternion> = ORDERED_CHAIN_PARTS.associateWith { Quaternion.IDENTITY }

private fun localRotation(rng: Random, amplitude: Float): Quaternion {
	val rx = (rng.nextFloat() * 2f - 1f) * amplitude
	val ry = (rng.nextFloat() * 2f - 1f) * amplitude * 0.5f
	val rz = (rng.nextFloat() * 2f - 1f) * amplitude * 0.5f
	return Quaternion.rotationAroundXAxis(rx) *
		Quaternion.rotationAroundYAxis(ry) *
		Quaternion.rotationAroundZAxis(rz)
}

/**
 * A pose where both ankles are at the same height: the hip stays upright (so the hip width offset
 * does not tilt) and both legs share the same rotation. Covers squats and torso bends with both
 * feet planted.
 */
private fun symmetricPose(rng: Random, amplitude: Float): Map<BodyPart, Quaternion> {
	val world = HashMap<BodyPart, Quaternion>()
	world[BodyPart.HEAD] = Quaternion.IDENTITY
	var parent = Quaternion.IDENTITY
	for (part in listOf(
		BodyPart.NECK,
		BodyPart.UPPER_CHEST,
		BodyPart.LOWER_CHEST,
		BodyPart.UPPER_WAIST,
		BodyPart.LOWER_WAIST,
	)) {
		parent *= localRotation(rng, amplitude)
		world[part] = parent
	}
	world[BodyPart.HIP] = Quaternion.IDENTITY
	val upper = localRotation(rng, amplitude)
	world[BodyPart.LEFT_UPPER_LEG] = upper
	world[BodyPart.RIGHT_UPPER_LEG] = upper
	val lower = upper * localRotation(rng, amplitude)
	world[BodyPart.LEFT_LOWER_LEG] = lower
	world[BodyPart.RIGHT_LOWER_LEG] = lower
	return world
}

/** A pose where one foot is clearly lifted: legs share no rotation and tilt the pelvis. */
private fun liftedPose(rng: Random, amplitude: Float): Map<BodyPart, Quaternion> {
	val world = HashMap<BodyPart, Quaternion>()
	world[BodyPart.HEAD] = Quaternion.IDENTITY
	var parent = Quaternion.IDENTITY
	for (part in ORDERED_CHAIN_PARTS) {
		if (part == BodyPart.LEFT_UPPER_LEG || part == BodyPart.RIGHT_UPPER_LEG) {
			parent = Quaternion.IDENTITY
		}
		parent *= localRotation(rng, amplitude)
		world[part] = parent
	}
	return world
}

private fun buildFrame(
	world: Map<BodyPart, Quaternion>,
	headPosition: Vector3,
	floorLevel: Float,
	liftedLeg: BodyPart? = null,
): AutoBoneFrame {
	val bones: BodyPartMap<RecordedBone> = bodyPartMap()
	for (part in AutoBone.CHAIN_PARTS) {
		val lifted = part == liftedLeg
		bones[part] = RecordedBone(
			rotation = world[part] ?: Quaternion.IDENTITY,
			acceleration = if (lifted) Vector3(5f, 0f, 0f) else Vector3.ZERO,
			position = if (part == BodyPart.HEAD) headPosition else null,
			isRotationActive = true,
			isAccelerationActive = lifted,
			isPositionActive = part == BodyPart.HEAD,
		)
	}
	return AutoBoneFrame(floorLevel = floorLevel, skeletonHeight = HEIGHT, bones = bones)
}

/**
 * Builds a frame from a pose and the "true" lengths, positioning the head so the lower ankle rests
 * on the floor. A foot that is higher than the other is marked as moving (high acceleration).
 */
private fun plantedFrame(world: Map<BodyPart, Quaternion>, truth: Map<SkeletonBone, Float>): AutoBoneFrame {
	val probe = buildFrame(world, Vector3.ZERO, 0f)
	val skeleton = AutoBone.chainSkeleton(probe, truth)
	val leftY = skeleton.getValue(BodyPart.LEFT_LOWER_LEG).tailPosition.y
	val rightY = skeleton.getValue(BodyPart.RIGHT_LOWER_LEG).tailPosition.y
	val headY = -min(leftY, rightY)
	val liftedLeg = when {
		rightY - leftY > 0.005f -> BodyPart.RIGHT_LOWER_LEG
		leftY - rightY > 0.005f -> BodyPart.LEFT_LOWER_LEG
		else -> null
	}
	return buildFrame(world, Vector3(0f, headY, 0f), 0f, liftedLeg)
}

private fun plantedRecording(
	truth: Map<SkeletonBone, Float>,
	frameCount: Int,
	seed: Int,
	pose: (Random, Float) -> Map<BodyPart, Quaternion> = ::symmetricPose,
): List<AutoBoneFrame> {
	val rng = Random(seed)
	return (0 until frameCount).map { index ->
		val world = if (index % 5 == 0) identityPose() else pose(rng, 1.0f)
		plantedFrame(world, truth)
	}
}

class AutoBoneTest {
	@Test
	fun `recovers the true proportions from varied planted poses`() = runTest {
		val truth = perturbedTruth()
		val prior = defaultLengths()
		val frames = plantedRecording(truth, frameCount = 1500, seed = 7)

		val result = AutoBone.process(frames, currentLengths = prior, prior = prior)

		for (bone in AutoBone.ADJUSTABLE_BONES) {
			// Hip width does not affect the ankle height while the pelvis stays upright.
			if (bone == SkeletonBone.HIPS_WIDTH) continue
			val expected = truth.getValue(bone)
			val actual = result.lengths.getValue(bone)
			assertEquals(expected, actual, expected * 0.03f, bone.name)
			val spec = BONE_SPECS.getValue(bone)
			assertTrue(actual in spec.min..spec.max, "${bone.name} out of bounds: $actual")
		}
		assertTrue(result.footRmsError < 0.005f, "foot RMS error too high: ${result.footRmsError}")
	}

	@Test
	fun `stays accurate with a minority of lifted feet`() = runTest {
		val truth = perturbedTruth()
		val prior = defaultLengths()
		val planted = plantedRecording(truth, frameCount = 300, seed = 3)
		val lifted = plantedRecording(truth, frameCount = 60, seed = 4, pose = ::liftedPose)
		val frames = (planted + lifted).shuffled(Random(9))

		val result = AutoBone.process(frames, currentLengths = prior, prior = prior)

		for (bone in AutoBone.ADJUSTABLE_BONES) {
			if (bone == SkeletonBone.HIPS_WIDTH) continue
			val expected = truth.getValue(bone)
			val actual = result.lengths.getValue(bone)
			assertEquals(expected, actual, expected * 0.05f, bone.name)
		}
	}

	@Test
	fun `clamps a bone to its allowed range and re-solves the rest`() = runTest {
		val prior = defaultLengths()
		val neckMax = BONE_SPECS.getValue(SkeletonBone.NECK).max
		val truth = prior + (SkeletonBone.NECK to neckMax + 0.02f)
		val frames = plantedRecording(truth, frameCount = 600, seed = 5)

		// The expected lengths themselves are beyond the limit, so the fit must clamp the bone.
		val result = AutoBone.process(frames, currentLengths = prior, prior = truth)

		assertEquals(neckMax, result.lengths.getValue(SkeletonBone.NECK), 1e-4f, "NECK")
		for (bone in AutoBone.ADJUSTABLE_BONES) {
			val spec = BONE_SPECS.getValue(bone)
			assertTrue(result.lengths.getValue(bone) in spec.min..spec.max, bone.name)
		}
	}

	@Test
	fun `a static standing pose keeps the prior proportions`() = runTest {
		val prior = defaultLengths()
		val straight = (0 until 50).map { plantedFrame(identityPose(), prior) }

		val result = AutoBone.process(straight, currentLengths = prior, prior = prior)

		for (bone in AutoBone.ADJUSTABLE_BONES) {
			assertEquals(prior.getValue(bone), result.lengths.getValue(bone), prior.getValue(bone) * 0.02f, bone.name)
		}
	}

	@Test
	fun `reports the estimated height as the sum of the height bones`() = runTest {
		val truth = perturbedTruth()
		val prior = defaultLengths()
		val frames = plantedRecording(truth, frameCount = 200, seed = 3)

		val result = AutoBone.process(frames, currentLengths = prior, prior = prior)

		val heightBones = listOf(
			SkeletonBone.NECK,
			SkeletonBone.UPPER_CHEST,
			SkeletonBone.LOWER_CHEST,
			SkeletonBone.UPPER_WAIST,
			SkeletonBone.LOWER_WAIST,
			SkeletonBone.HIP,
			SkeletonBone.UPPER_LEG,
			SkeletonBone.LOWER_LEG,
		)
		val expectedHeight = heightBones.sumOf { truth.getValue(it).toDouble() }.toFloat()
		assertEquals(expectedHeight, result.height, expectedHeight * 0.02f)
	}

	@Test
	fun `unusable recording is rejected`() = runTest {
		val prior = defaultLengths()
		val empty = emptyList<AutoBoneFrame>()
		assertFailsWith<IllegalArgumentException> {
			AutoBone.process(empty, currentLengths = prior, prior = prior)
		}
	}
}

class AutoBoneRecorderTest {
	@Test
	fun `records frames at the configured rate then completes`() {
		val recorder = AutoBoneRecorder(sampleRateMs = 10, sampleCount = 3)
		val state = DEFAULT_SKELETON_STATE
		val inputs = state.boneInputs

		assertTrue(recorder.startRecording())
		recorder.sample(state, inputs, nowNanos = 0)
		assertEquals(1, recorder.status.value.recordedFrames)
		recorder.sample(state, inputs, nowNanos = 5_000_000)
		assertEquals(1, recorder.status.value.recordedFrames)
		recorder.sample(state, inputs, nowNanos = 10_000_000)
		assertEquals(2, recorder.status.value.recordedFrames)
		recorder.sample(state, inputs, nowNanos = 20_000_000)

		assertEquals(RecordingState.COMPLETE, recorder.status.value.state)
		assertEquals(3, recorder.status.value.recordedFrames)
		val frames = recorder.takeFrames()
		assertNotNull(frames)
		assertEquals(3, frames.size)
		assertNull(recorder.takeFrames())
	}

	@Test
	fun `cancelling discards the recording`() {
		val recorder = AutoBoneRecorder(sampleRateMs = 10, sampleCount = 3)
		val state = DEFAULT_SKELETON_STATE

		recorder.startRecording()
		recorder.sample(state, state.boneInputs, nowNanos = 0)
		recorder.cancelRecording()

		assertEquals(RecordingState.CANCELLED, recorder.status.value.state)
		assertNull(recorder.takeFrames())
	}

	@Test
	fun `stopping keeps the frames captured so far`() {
		val recorder = AutoBoneRecorder(sampleRateMs = 10, sampleCount = 10)
		val state = DEFAULT_SKELETON_STATE

		recorder.startRecording()
		recorder.sample(state, state.boneInputs, nowNanos = 0)
		recorder.sample(state, state.boneInputs, nowNanos = 10_000_000)
		recorder.stopRecording()

		assertEquals(RecordingState.COMPLETE, recorder.status.value.state)
		assertEquals(2, recorder.takeFrames()?.size)
	}
}
