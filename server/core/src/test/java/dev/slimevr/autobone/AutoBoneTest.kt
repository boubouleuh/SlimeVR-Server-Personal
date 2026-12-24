package dev.slimevr.autobone

import dev.slimevr.skeleton.BONE_SPECS
import dev.slimevr.skeleton.BodyPartMap
import dev.slimevr.skeleton.DEFAULT_SKELETON_STATE
import dev.slimevr.skeleton.bodyPartMap
import dev.slimevr.skeleton.computeDefaultProportionsByBone
import dev.slimevr.skeleton.height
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
	val base = defaultLengths()
	val factors = mapOf(
		SkeletonBone.NECK to 1.12f,
		SkeletonBone.UPPER_CHEST to 0.93f,
		SkeletonBone.LOWER_CHEST to 1.08f,
		SkeletonBone.UPPER_WAIST to 0.95f,
		SkeletonBone.LOWER_WAIST to 1.10f,
		SkeletonBone.HIP to 1.15f,
		SkeletonBone.HIPS_WIDTH to 1.10f,
		SkeletonBone.UPPER_LEG to 1.06f,
	)
	// The user height anchors the fit, so the true skeleton must have it: the shin takes the rest
	return heightMatched(base, factors)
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

/**
 * Checks what tracking depends on: the torso length as a whole, the thigh and the shin. How the
 * torso splits between its bones hardly shows in floor contacts and follows the prior.
 */
internal fun assertBodyRecovered(truth: Map<SkeletonBone, Float>, lengths: Map<SkeletonBone, Float>, tolerance: Float) {
	val torso = listOf(
		SkeletonBone.NECK,
		SkeletonBone.UPPER_CHEST,
		SkeletonBone.LOWER_CHEST,
		SkeletonBone.UPPER_WAIST,
		SkeletonBone.LOWER_WAIST,
		SkeletonBone.HIP,
	)
	val expectedTorso = torso.sumOf { truth.getValue(it).toDouble() }.toFloat()
	val actualTorso = torso.sumOf { lengths.getValue(it).toDouble() }.toFloat()
	assertEquals(expectedTorso, actualTorso, expectedTorso * tolerance, "torso")
	for (bone in listOf(SkeletonBone.UPPER_LEG, SkeletonBone.LOWER_LEG)) {
		assertEquals(truth.getValue(bone), lengths.getValue(bone), truth.getValue(bone) * tolerance, bone.name)
	}
}

class AutoBoneTest {
	@Test
	fun `a back that rounds while squatting does not distort the legs`() = runTest {
		val truth = perturbedTruth()
		val frames = List(600) { i ->
			// Squats of varying depth, the head dropping 5 cm per radian of hip flexion
			val flexion = 1.5f * (i % 60) / 59f
			val thigh = Quaternion.rotationAroundXAxis(flexion)
			val shin = Quaternion.rotationAroundXAxis(-0.3f * flexion * ((i / 60) % 3) / 2f)
			val frame = plantedFrame(
				identityPose() +
					mapOf(
						BodyPart.LEFT_UPPER_LEG to thigh,
						BodyPart.RIGHT_UPPER_LEG to thigh,
						BodyPart.LEFT_LOWER_LEG to shin,
						BodyPart.RIGHT_LOWER_LEG to shin,
					),
				truth,
			)
			val head = frame.bones.getValue(BodyPart.HEAD)
			val rounded = bodyPartMap<RecordedBone>().also { it.putAll(frame.bones) }
			rounded[BodyPart.HEAD] = head.copy(position = head.position!! - Vector3(0f, 0.05f * flexion, 0f))
			frame.copy(bones = rounded)
		}

		val result = AutoBone.process(frames, defaultLengths(), defaultLengths(), 20)

		// Without the rounding term the thigh comes out 6 cm too long
		assertEquals(truth.getValue(SkeletonBone.UPPER_LEG), result.lengths.getValue(SkeletonBone.UPPER_LEG), 0.025f, "thigh")
		assertEquals(truth.getValue(SkeletonBone.LOWER_LEG), result.lengths.getValue(SkeletonBone.LOWER_LEG), 0.035f, "shin")
	}

	@Test
	fun `recovers the true proportions from varied planted poses`() = runTest {
		val truth = perturbedTruth()
		val prior = defaultLengths()
		val frames = plantedRecording(truth, frameCount = 1500, seed = 7)

		val result = AutoBone.process(frames, currentLengths = prior, prior = prior)

		assertBodyRecovered(truth, result.lengths, 0.03f)

		for (bone in AutoBone.ADJUSTABLE_BONES) {
			val spec = BONE_SPECS.getValue(bone)
			assertTrue(result.lengths.getValue(bone) in spec.min..spec.max, "${bone.name} out of bounds")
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

		assertBodyRecovered(truth, result.lengths, 0.05f)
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
	fun `a recording without sitting is refused instead of returning the prior`() = runTest {
		val prior = defaultLengths()
		val straight = (0 until 50).map { plantedFrame(identityPose(), prior) }

		val error = assertFailsWith<IllegalStateException> {
			AutoBone.process(straight, currentLengths = prior, prior = prior)
		}
		assertTrue("sitting pose" in error.message.orEmpty(), error.message)
	}

	@Test
	fun `a lost thigh tracker is refused by name`() = runTest {
		val prior = defaultLengths()
		// The thigh tracker stopped: its bone is frozen upright and marked inactive
		val frames = plantedRecording(prior, frameCount = 300, seed = 2).map { frame ->
			val bones: BodyPartMap<RecordedBone> = bodyPartMap()
			for ((part, rec) in frame.bones) {
				bones[part] = if (part == BodyPart.RIGHT_UPPER_LEG) {
					rec.copy(rotation = Quaternion.IDENTITY, isRotationActive = false)
				} else {
					rec
				}
			}
			frame.copy(bones = bones)
		}

		val error = assertFailsWith<IllegalStateException> {
			AutoBone.process(frames, currentLengths = prior, prior = prior)
		}
		assertTrue("RIGHT_UPPER_LEG" in error.message.orEmpty(), error.message)
	}

	@Test
	fun `a wrong floor level does not change the fit`() = runTest {
		val truth = perturbedTruth()
		val prior = defaultLengths()
		val frames = plantedRecording(truth, frameCount = 600, seed = 11)
		val reference = AutoBone.process(frames, currentLengths = prior, prior = prior)

		for (offset in listOf(-0.08f, 0.08f)) {
			// The skeleton's floor level follows its current proportions, it is not a measurement
			val shifted = frames.map { it.copy(floorLevel = it.floorLevel + offset) }
			val result = AutoBone.process(shifted, currentLengths = prior, prior = prior)
			for (bone in AutoBone.ADJUSTABLE_BONES) {
				assertEquals(reference.lengths.getValue(bone), result.lengths.getValue(bone), 0.01f, "$bone, floor off by $offset")
			}
			assertEquals(0f, requireNotNull(result.diagnostics).floorLevel, 0.015f, "floor found by the fit")
		}
	}

	@Test
	fun `calibrating again from a fitted result does not drift`() = runTest {
		val truth = perturbedTruth()
		val prior = defaultLengths()
		val frames = plantedRecording(truth, frameCount = 600, seed = 13)

		val first = AutoBone.process(frames, currentLengths = prior, prior = prior)
		val second = AutoBone.process(frames, currentLengths = first.lengths, prior = prior)

		for (bone in AutoBone.ADJUSTABLE_BONES) {
			assertEquals(first.lengths.getValue(bone), second.lengths.getValue(bone), 0.002f, bone.name)
		}
		assertEquals(prior.height(), second.height, 0.01f)
	}

	@Test
	fun `the same pose held for a long time counts once`() {
		val frame = plantedFrame(identityPose(), defaultLengths())
		assertEquals(1, distinctLegPoses(List(200) { frame }).size)
	}

	@Test
	fun `a held pose keeps the frame where the feet are still`() {
		val still = plantedFrame(identityPose(), defaultLengths())
		val bones: BodyPartMap<RecordedBone> = bodyPartMap()
		for ((part, rec) in still.bones) {
			val isShin = part == BodyPart.LEFT_LOWER_LEG || part == BodyPart.RIGHT_LOWER_LEG
			bones[part] = if (isShin) rec.copy(acceleration = Vector3(5f, 0f, 0f), isAccelerationActive = true) else rec
		}
		val moving = still.copy(bones = bones)

		assertEquals(listOf(still), distinctLegPoses(listOf(moving, still, moving)))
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
