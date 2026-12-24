package dev.slimevr.autobone

import dev.slimevr.buildTestSettings
import dev.slimevr.config.Settings
import dev.slimevr.skeleton.BodyPartMap
import dev.slimevr.skeleton.DEFAULT_SKELETON_STATE
import dev.slimevr.skeleton.InputSkeleton
import dev.slimevr.skeleton.bodyPartMap
import dev.slimevr.skeleton.computeDefaultProportionsByBone
import dev.slimevr.skeleton.height
import dev.slimevr.skeleton.inputprocessors.ArmsInputProcessor
import dev.slimevr.skeleton.inputprocessors.DirectLinkInputProcessor
import dev.slimevr.skeleton.inputprocessors.FallbackInputProcessor
import dev.slimevr.skeleton.inputprocessors.NeckInputProcessor
import dev.slimevr.skeleton.inputprocessors.SpineInputProcessor
import dev.slimevr.skeleton.toBoneOffsets
import io.github.axisangles.ktmath.Quaternion
import io.github.axisangles.ktmath.Vector3
import kotlinx.coroutines.test.runTest
import solarxr_protocol.datatypes.BodyPart
import solarxr_protocol.rpc.SkeletonBone
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.acos
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.sin
import kotlin.math.sqrt
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertTrue

internal const val TALL = 1.6f
internal const val DEGREE = (PI / 180.0).toFloat()

private val ARM_PARTS = listOf(
	BodyPart.LEFT_SHOULDER,
	BodyPart.RIGHT_SHOULDER,
	BodyPart.LEFT_UPPER_ARM,
	BodyPart.RIGHT_UPPER_ARM,
	BodyPart.LEFT_LOWER_ARM,
	BodyPart.RIGHT_LOWER_ARM,
	BodyPart.LEFT_HAND,
	BodyPart.RIGHT_HAND,
)

/** Rotation profile of the true torso lean from the hip (0.1) up to the chest (0.9). */
private val TORSO_LEAN_PROFILE = mapOf(
	BodyPart.HIP to 0.10f,
	BodyPart.LOWER_WAIST to 0.30f,
	BodyPart.UPPER_WAIST to 0.50f,
	BodyPart.LOWER_CHEST to 0.72f,
	BodyPart.UPPER_CHEST to 0.90f,
)

/** The trackers the user actually has: chest, hip, legs, feet, upper arms, HMD and controllers. */
private val USER_MEASURED_PARTS = setOf(
	BodyPart.UPPER_CHEST,
	BodyPart.HIP,
	BodyPart.LEFT_UPPER_LEG,
	BodyPart.RIGHT_UPPER_LEG,
	BodyPart.LEFT_LOWER_LEG,
	BodyPart.RIGHT_LOWER_LEG,
	BodyPart.LEFT_FOOT,
	BodyPart.RIGHT_FOOT,
	BodyPart.LEFT_UPPER_ARM,
	BodyPart.RIGHT_UPPER_ARM,
)

private val MEASURED_WAIST_PARTS = setOf(
	BodyPart.LOWER_CHEST,
	BodyPart.UPPER_WAIST,
	BodyPart.LOWER_WAIST,
)

private val MEASURED_ARM_PARTS = setOf(
	BodyPart.LEFT_SHOULDER,
	BodyPart.RIGHT_SHOULDER,
	BodyPart.LEFT_LOWER_ARM,
	BodyPart.RIGHT_LOWER_ARM,
)

internal fun realisticDefaultLengths(): Map<SkeletonBone, Float> = computeDefaultProportionsByBone(TALL).mapKeys { SkeletonBone.valueOf(it.key) }

/** Applies [factors] to [prior], then adjusts the lower leg so the total height is unchanged. */
internal fun heightMatched(
	prior: Map<SkeletonBone, Float>,
	factors: Map<SkeletonBone, Float>,
): Map<SkeletonBone, Float> {
	val truth = prior.toMutableMap()
	for ((bone, factor) in factors) {
		truth[bone] = truth.getValue(bone) * factor
	}
	val missing = prior.height() - truth.height()
	truth[SkeletonBone.LOWER_LEG] = truth.getValue(SkeletonBone.LOWER_LEG) + missing
	return truth
}

internal fun spinX(deg: Float) = Quaternion.rotationAroundXAxis(deg * DEGREE)
internal fun spinY(deg: Float) = Quaternion.rotationAroundYAxis(deg * DEGREE)
internal fun spinZ(deg: Float) = Quaternion.rotationAroundZAxis(deg * DEGREE)

/** A torso bone leaning forward by [deg] has its down-vector tilted backward (+Z). */
internal fun leanForward(deg: Float) = spinX(-deg)

internal data class ArmPose(
	val upperL: Quaternion = Quaternion.IDENTITY,
	val upperR: Quaternion = Quaternion.IDENTITY,
	val handL: Quaternion = Quaternion.IDENTITY,
	val handR: Quaternion = Quaternion.IDENTITY,
	val lowerL: Quaternion = Quaternion.IDENTITY,
	val lowerR: Quaternion = Quaternion.IDENTITY,
	val shoulderL: Quaternion = Quaternion.IDENTITY,
	val shoulderR: Quaternion = Quaternion.IDENTITY,
)

private fun probeFrame(rotations: Map<BodyPart, Quaternion>, headPosition: Vector3): AutoBoneFrame {
	val bones = bodyPartMap<RecordedBone>()
	for (part in AutoBone.CHAIN_PARTS) {
		bones[part] = RecordedBone(
			rotation = rotations[part] ?: Quaternion.IDENTITY,
			acceleration = Vector3.ZERO,
			position = if (part == BodyPart.HEAD) headPosition else null,
			isRotationActive = true,
			isAccelerationActive = false,
			isPositionActive = part == BodyPart.HEAD,
		)
	}
	return AutoBoneFrame(floorLevel = 0f, skeletonHeight = TALL, bones = bones)
}

internal data class TruePose(
	val world: Map<BodyPart, Quaternion>,
	val headPosition: Vector3,
	val headRotation: Quaternion,
	val liftedL: Boolean = false,
	val liftedR: Boolean = false,
)

/**
 * Builds a pose whose true kinematics place the ankles on the floor (or [ankleLift] above it),
 * using the true [lengths] and the true torso lean distribution.
 */
internal fun truePose(
	lengths: Map<SkeletonBone, Float>,
	hipWorld: Quaternion,
	chestWorld: Quaternion,
	hipFlexDeg: Float,
	kneeBendDeg: Float,
	headRotation: Quaternion = Quaternion.IDENTITY,
	ankleLift: Float = 0f,
	footPitchL: Float = 0f,
	footPitchR: Float = 0f,
	liftedL: Boolean = false,
	liftedR: Boolean = false,
	arm: ArmPose = ArmPose(),
): TruePose {
	val world = HashMap<BodyPart, Quaternion>()
	world[BodyPart.HIP] = hipWorld
	world[BodyPart.UPPER_CHEST] = chestWorld
	world[BodyPart.NECK] = chestWorld
	for (part in listOf(BodyPart.LOWER_WAIST, BodyPart.UPPER_WAIST, BodyPart.LOWER_CHEST)) {
		val t = TORSO_LEAN_PROFILE.getValue(part) / TORSO_LEAN_PROFILE.getValue(BodyPart.UPPER_CHEST)
		world[part] = hipWorld.interpR(chestWorld, t)
	}

	val offsets = toBoneOffsets(lengths)
	val upperTail = offsets.tail.getValue(BodyPart.LEFT_UPPER_LEG)
	val lowerTail = offsets.tail.getValue(BodyPart.LEFT_LOWER_LEG)
	val upperDrop = -upperTail.y
	val lowerDrop = -lowerTail.y
	val lowerShift = lowerTail.z

	val probe = AutoBone.chainSkeleton(probeFrame(world, Vector3.ZERO), lengths)
	val hipL0 = probe.getValue(BodyPart.LEFT_UPPER_LEG).headPosition.y
	val hipR0 = probe.getValue(BodyPart.RIGHT_UPPER_LEG).headPosition.y
	val cosHip = cos(hipFlexDeg * DEGREE)
	val targetHipY = upperDrop * cosHip + lowerDrop * cos(kneeBendDeg * DEGREE) + ankleLift
	val headY = targetHipY - (hipL0 + hipR0) / 2f

	fun lowerLeg(hipY: Float): Quaternion {
		// Rotating (0, -lowerDrop, lowerShift) about X by -phi gives a vertical drop of
		// lowerDrop*cos(phi) - lowerShift*sin(phi); solve it for the wanted ankle height.
		val reach = sqrt(lowerDrop * lowerDrop + lowerShift * lowerShift)
		val delta = atan2(lowerShift, lowerDrop)
		val cosTerm = ((hipY - upperDrop * cosHip - ankleLift) / reach).coerceIn(-1f, 1f)
		val phi = acos(cosTerm) - delta
		return Quaternion.rotationAroundXAxis(-phi)
	}

	val upper = spinX(hipFlexDeg)
	world[BodyPart.LEFT_UPPER_LEG] = if (liftedL) upper * spinX(-80f) else upper
	world[BodyPart.RIGHT_UPPER_LEG] = if (liftedR) upper * spinX(-80f) else upper
	world[BodyPart.LEFT_LOWER_LEG] = if (liftedL) spinX(-80f) else lowerLeg(headY + hipL0)
	world[BodyPart.RIGHT_LOWER_LEG] = if (liftedR) spinX(-80f) else lowerLeg(headY + hipR0)
	world[BodyPart.LEFT_FOOT] = spinX(footPitchL)
	world[BodyPart.RIGHT_FOOT] = spinX(footPitchR)
	for (part in ARM_PARTS) {
		world[part] = Quaternion.IDENTITY
	}
	world[BodyPart.LEFT_UPPER_ARM] = arm.upperL
	world[BodyPart.RIGHT_UPPER_ARM] = arm.upperR
	world[BodyPart.LEFT_HAND] = arm.handL
	world[BodyPart.RIGHT_HAND] = arm.handR
	world[BodyPart.LEFT_LOWER_ARM] = arm.lowerL
	world[BodyPart.RIGHT_LOWER_ARM] = arm.lowerR
	world[BodyPart.LEFT_SHOULDER] = arm.shoulderL
	world[BodyPart.RIGHT_SHOULDER] = arm.shoulderR

	// The feet stay where they are and the head moves over them, as on a real floor
	val body = AutoBone.chainSkeleton(probeFrame(world, Vector3(0f, headY, 0f)), lengths)
	val planted = listOfNotNull(
		body.getValue(BodyPart.LEFT_LOWER_LEG).tailPosition.takeIf { !liftedL },
		body.getValue(BodyPart.RIGHT_LOWER_LEG).tailPosition.takeIf { !liftedR },
	)
	val feet = if (planted.isEmpty()) Vector3.ZERO else planted.reduce { a, b -> a + b } * (1f / planted.size)

	return TruePose(
		world = world,
		headPosition = Vector3(-feet.x, headY, -feet.z),
		headRotation = headRotation,
		liftedL = liftedL,
		liftedR = liftedR,
	)
}

/**
 * The AutoBone protocol: standing, head circle, upright squats, bend+squat, twist left/right +
 * reach, hula hoop. The upright squats keep the torso straight so the leg lengths stay measurable
 * even without waist trackers.
 */
internal fun protocolPose(fraction: Float, lengths: Map<SkeletonBone, Float>): TruePose {
	val f = fraction
	return when {
		f < 0.10f -> truePose(lengths, Quaternion.IDENTITY, Quaternion.IDENTITY, 0f, 0f)

		f < 0.20f -> {
			// Roll the head in a circle.
			val p = (f - 0.10f) / 0.10f
			val angle = p * 360f
			val head = spinX(20f * sin(angle * DEGREE)) * spinZ(20f * cos(angle * DEGREE)) * spinY(30f * sin(angle * DEGREE))
			truePose(lengths, Quaternion.IDENTITY, Quaternion.IDENTITY, 0f, 0f, headRotation = head)
		}

		f < 0.40f -> {
			// Deep upright squat: the torso stays straight while the hips and knees flex, with the
			// hip/knee ratio changing over the phase so the three vertical bones are separable.
			val p = (f - 0.20f) / 0.20f
			val depth = sin(PI.toFloat() * p)
			val ratio = cos(3f * PI.toFloat() * p)
			val arm = ArmPose(
				upperL = spinX(60f * depth),
				upperR = spinX(60f * depth),
				handL = spinX(100f * depth),
				handR = spinX(100f * depth),
				lowerL = spinX(85f * depth),
				lowerR = spinX(85f * depth),
				shoulderL = spinX(10f * depth),
				shoulderR = spinX(10f * depth),
			)
			truePose(
				lengths,
				Quaternion.IDENTITY,
				Quaternion.IDENTITY,
				(65f + 14f * ratio) * depth,
				(50f - 12f * ratio) * depth,
				arm = arm,
			)
		}

		f < 0.55f -> {
			// Bend the back forward and squat.
			val p = (f - 0.40f) / 0.15f
			val depth = sin(PI.toFloat() * p)
			val bend = 55f * depth
			val arm = ArmPose(
				upperL = spinX(45f * depth),
				upperR = spinX(45f * depth),
				handL = spinX(85f * depth),
				handR = spinX(85f * depth),
				lowerL = spinX(70f * depth),
				lowerR = spinX(70f * depth),
			)
			truePose(lengths, leanForward(0.10f * bend), leanForward(0.90f * bend), 50f * depth, 40f * depth, arm = arm)
		}

		f < 0.79f -> {
			// Twist the upper body left then right and reach down.
			val left = f < 0.67f
			val start = if (left) 0.55f else 0.67f
			val p = (f - start) / 0.12f
			val sign = if (left) 1f else -1f
			val depth = sin(PI.toFloat() * p)
			val twist = 60f * depth
			val bend = 25f * depth
			val arm = ArmPose(
				upperL = spinZ(-70f * depth),
				upperR = spinZ(70f * depth),
				handL = spinZ(-95f * depth),
				handR = spinZ(95f * depth),
				lowerL = spinZ(-82f * depth),
				lowerR = spinZ(82f * depth),
			)
			truePose(
				lengths,
				spinY(0.15f * sign * twist) * leanForward(0.10f * bend),
				spinY(sign * twist) * leanForward(0.90f * bend),
				20f * depth,
				15f * depth,
				arm = arm,
			)
		}

		else -> {
			// Roll the whole trunk sideways (chest and pelvis stay aligned), with the knees slightly
			// bent: the pelvis roll identifies the hip width without any imputed torso bend.
			val p = (f - 0.79f) / 0.21f
			val a = p * 2f * PI.toFloat() * 2.5f
			val tilt = spinZ(14f * sin(a)) * leanForward(4f * cos(a))
			val hip = tilt
			val chest = tilt
			val arm = ArmPose(
				upperL = spinX(25f + 15f * sin(a)),
				upperR = spinX(25f + 15f * sin(a)),
				handL = spinX(55f + 20f * cos(a)),
				handR = spinX(55f + 20f * cos(a)),
				lowerL = spinX(40f + 18f * cos(a)),
				lowerR = spinX(40f + 18f * cos(a)),
			)
			truePose(lengths, hip, chest, 18f, 22f, arm = arm)
		}
	}
}

/**
 * Sit down on a chair and stand back up several times: both feet stay flat on the floor, the thighs
 * go horizontal (knees ~84°) while the pelvis tilts relative to the chest (~24° at the bottom).
 * This is what users who cannot squat deeply actually record, and the bent frames are the ones
 * that separate the thigh length from the shin length.
 */
internal fun sittingPose(fraction: Float, lengths: Map<SkeletonBone, Float>, liftAtBottom: Float = 0f): TruePose {
	val cycle = (fraction * 3f) % 1f
	val s = sin(PI.toFloat() * cycle)
	val depth = s * s
	val hipLean = 8f * depth
	return truePose(
		lengths,
		hipWorld = leanForward(hipLean),
		chestWorld = leanForward(hipLean + 24f * depth),
		hipFlexDeg = 84f * depth,
		kneeBendDeg = 6f * depth,
		ankleLift = if (depth > 0.25f) liftAtBottom else 0f,
	)
}

/**
 * A recording built the way the server records one: only the measured trackers are active and the
 * imputed bones (neck, waist, shoulders, forearms) come from the real input processors.
 */
internal class RealisticRecording(
	val settings: Settings,
	val truth: Map<SkeletonBone, Float>,
	val current: Map<SkeletonBone, Float>,
	val waistTracked: Boolean = false,
	val armTrackers: Boolean = false,
) {
	private val fallback = FallbackInputProcessor()
	private val spine = SpineInputProcessor(settings)
	private val neck = NeckInputProcessor()
	private val directLink = DirectLinkInputProcessor()
	private val arms = ArmsInputProcessor()
	private val measured: Set<BodyPart> = USER_MEASURED_PARTS +
		(if (waistTracked) MEASURED_WAIST_PARTS else emptySet()) +
		(if (armTrackers) MEASURED_ARM_PARTS else emptySet())
	private val currentHeight = current.height()
	private val floorLevel = truth.height() - currentHeight

	fun frame(pose: TruePose): AutoBoneFrame {
		val inputs: InputSkeleton = BodyPartMap(DEFAULT_SKELETON_STATE.boneInputs)
		inputs[BodyPart.HEAD] = inputs.getValue(BodyPart.HEAD).copy(
			rotation = pose.headRotation,
			position = pose.headPosition,
			isRotationActive = true,
			isPositionActive = true,
		)
		for (part in measured) {
			inputs[part] = inputs.getValue(part).copy(
				rotation = pose.world.getValue(part),
				isRotationActive = true,
			)
		}
		// Controllers: measured rotation, position set below from the true arm.
		for (part in listOf(BodyPart.LEFT_HAND, BodyPart.RIGHT_HAND)) {
			inputs[part] = inputs.getValue(part).copy(
				rotation = pose.world.getValue(part),
				isRotationActive = true,
			)
		}
		for (part in listOf(BodyPart.LEFT_FOOT, BodyPart.RIGHT_FOOT)) {
			inputs[part] = inputs.getValue(part).copy(
				acceleration = Vector3.ZERO,
				isAccelerationActive = true,
			)
		}
		if (pose.liftedL) {
			inputs[BodyPart.LEFT_FOOT] = inputs.getValue(BodyPart.LEFT_FOOT).copy(acceleration = Vector3(5f, 0f, 0f))
		}
		if (pose.liftedR) {
			inputs[BodyPart.RIGHT_FOOT] = inputs.getValue(BodyPart.RIGHT_FOOT).copy(acceleration = Vector3(5f, 0f, 0f))
		}

		val processed = BodyPartMap(inputs)
		fallback.process(processed, currentHeight)
		spine.process(processed, currentHeight)
		neck.process(processed, currentHeight)
		directLink.process(processed, currentHeight)
		arms.process(processed, currentHeight)

		val bones: BodyPartMap<RecordedBone> = bodyPartMap()
		for ((part, bone) in processed) {
			bones[part] = RecordedBone(
				rotation = bone.rotation,
				acceleration = bone.acceleration,
				position = bone.position,
				isRotationActive = bone.isRotationActive,
				isAccelerationActive = bone.isAccelerationActive,
				isPositionActive = bone.isPositionActive,
			)
		}
		// The controller position is where the true arm puts the hand.
		val armSkeleton = AutoBone.chainSkeleton(AutoBoneFrame(floorLevel, currentHeight, bones), truth)
		for (part in listOf(BodyPart.LEFT_HAND, BodyPart.RIGHT_HAND)) {
			val position = armSkeleton[part]?.headPosition ?: continue
			bones[part] = bones.getValue(part).copy(position = position, isPositionActive = true)
		}
		return AutoBoneFrame(floorLevel = floorLevel, skeletonHeight = currentHeight, bones = bones)
	}

	fun recording(frameCount: Int, poseAt: (Float, Map<SkeletonBone, Float>) -> TruePose = ::protocolPose): List<AutoBoneFrame> = (0 until frameCount).map { index ->
		frame(poseAt((index + 0.5f) / frameCount, truth))
	}
}

private fun redistributeHands(frame: AutoBoneFrame, offset: Vector3): AutoBoneFrame {
	val bones: BodyPartMap<RecordedBone> = bodyPartMap()
	for ((part, rec) in frame.bones) bones[part] = rec
	for (part in listOf(BodyPart.LEFT_HAND, BodyPart.RIGHT_HAND)) {
		val rec = bones[part] ?: continue
		bones[part] = rec.copy(position = (rec.position ?: Vector3.ZERO) + offset)
	}
	return AutoBoneFrame(frame.floorLevel, frame.skeletonHeight, bones)
}

class AutoBoneRealisticTest {
	@Test
	fun `imputed torso does not transfer length from the torso to the thigh`() = runTest {
		val settings = buildTestSettings(backgroundScope)
		val prior = realisticDefaultLengths()
		val recording = RealisticRecording(settings, prior, prior, waistTracked = false)
		val frames = recording.recording(1500)

		val result = AutoBone.process(frames, currentLengths = prior, prior = prior)

		for (bone in AutoBone.ADJUSTABLE_BONES) {
			assertEquals(
				prior.getValue(bone),
				result.lengths.getValue(bone),
				max(0.02f, prior.getValue(bone) * 0.05f),
				"$bone moved from the prior",
			)
		}
		assertEquals(prior.height(), result.height, 0.005f, "total height")
	}

	@Test
	fun `diagnostics tell measured and imputed bones apart`() = runTest {
		val settings = buildTestSettings(backgroundScope)
		val prior = realisticDefaultLengths()
		val recording = RealisticRecording(settings, prior, prior, waistTracked = false)
		val frames = recording.recording(1500)

		val result = AutoBone.process(frames, currentLengths = prior, prior = prior)
		val diagnostics = requireNotNull(result.diagnostics)

		assertTrue(SkeletonBone.UPPER_CHEST in diagnostics.measuredBones)
		assertTrue(SkeletonBone.HIP in diagnostics.measuredBones)
		assertTrue(SkeletonBone.UPPER_LEG in diagnostics.measuredBones)
		assertTrue(SkeletonBone.LOWER_LEG in diagnostics.measuredBones)
		assertTrue(SkeletonBone.UPPER_ARM in diagnostics.measuredBones)
		assertTrue(SkeletonBone.LOWER_CHEST !in diagnostics.measuredBones)
		assertTrue(SkeletonBone.UPPER_WAIST !in diagnostics.measuredBones)
		assertTrue(SkeletonBone.LOWER_WAIST !in diagnostics.measuredBones)
		assertTrue(SkeletonBone.NECK !in diagnostics.measuredBones)
		assertEquals(frames.size, diagnostics.framesTotal)
		assertTrue(diagnostics.framesUsed in 1..frames.size, "framesUsed=${diagnostics.framesUsed}")
		assertTrue(diagnostics.footRows > 0)
		// The controllers have positions, but the forearms are imputed: the positions are unusable.
		assertEquals(0, diagnostics.positionRows)
		// The leg lengths appear in the foot-floor rows, so they are data-constrained; the arm
		// lengths have no rows at all and stay at their prior, so they are not constrained.
		assertTrue(SkeletonBone.UPPER_LEG in diagnostics.constrainedBones)
		assertTrue(SkeletonBone.LOWER_LEG in diagnostics.constrainedBones)
		assertTrue(SkeletonBone.UPPER_CHEST in diagnostics.constrainedBones)
		assertTrue(SkeletonBone.UPPER_ARM !in diagnostics.constrainedBones)
		assertTrue(SkeletonBone.LOWER_ARM !in diagnostics.constrainedBones)
		assertEquals(AutoBone.ADJUSTABLE_BONES.toSet(), diagnostics.posteriorStd.keys)
	}

	@Test
	fun `legs are recovered from upright squats with an imputed torso`() = runTest {
		val settings = buildTestSettings(backgroundScope)
		val prior = realisticDefaultLengths()
		val truth = heightMatched(
			prior,
			mapOf(SkeletonBone.UPPER_LEG to 1.05f, SkeletonBone.UPPER_CHEST to 0.94f, SkeletonBone.UPPER_WAIST to 1.06f),
		)
		val recording = RealisticRecording(settings, truth, prior, waistTracked = false)
		val frames = recording.recording(1500)

		val result = AutoBone.process(frames, currentLengths = prior, prior = prior)

		assertEquals(truth.getValue(SkeletonBone.UPPER_LEG), result.lengths.getValue(SkeletonBone.UPPER_LEG), 0.015f, "UPPER_LEG")
		assertEquals(truth.getValue(SkeletonBone.LOWER_LEG), result.lengths.getValue(SkeletonBone.LOWER_LEG), 0.015f, "LOWER_LEG")
		assertTrue(result.footRmsError < 0.01f, "foot RMS error too high: ${result.footRmsError}")
	}

	@Test
	fun `legs are recovered from sitting with a bent torso`() = runTest {
		val settings = buildTestSettings(backgroundScope)
		val prior = realisticDefaultLengths()
		val truth = heightMatched(
			prior,
			mapOf(SkeletonBone.UPPER_LEG to 1.06f, SkeletonBone.UPPER_CHEST to 0.95f),
		)
		val recording = RealisticRecording(settings, truth, prior, waistTracked = false)
		val frames = recording.recording(1500) { f, lengths -> sittingPose(f, lengths) }

		val result = AutoBone.process(frames, currentLengths = prior, prior = prior)

		assertEquals(truth.getValue(SkeletonBone.UPPER_LEG), result.lengths.getValue(SkeletonBone.UPPER_LEG), 0.02f, "UPPER_LEG")
		assertEquals(truth.getValue(SkeletonBone.LOWER_LEG), result.lengths.getValue(SkeletonBone.LOWER_LEG), 0.02f, "LOWER_LEG")
		assertTrue(result.footRmsError < 0.01f, "foot RMS error too high: ${result.footRmsError}")
		val upperLegStd = result.diagnostics?.posteriorStd?.get(SkeletonBone.UPPER_LEG) ?: 1f
		assertTrue(upperLegStd < 0.018f, "UPPER_LEG still poorly determined: $upperLegStd m")
	}

	@Test
	fun `sitting with feet held off the floor is ignored`() = runTest {
		val settings = buildTestSettings(backgroundScope)
		val prior = realisticDefaultLengths()
		// The feet look flat and still to the foot trackers but are held well above the floor: the
		// bent-knee frames are inconsistent with the upright frames and must not warp the fit.
		val recording = RealisticRecording(settings, prior, prior, waistTracked = false)
		val frames = recording.recording(1500) { f, lengths -> sittingPose(f, lengths, liftAtBottom = 0.12f) }

		val result = AutoBone.process(frames, currentLengths = prior, prior = prior)

		assertEquals(prior.height(), result.height, 0.01f, "height")
		assertEquals(
			prior.getValue(SkeletonBone.UPPER_CHEST),
			result.lengths.getValue(SkeletonBone.UPPER_CHEST),
			max(0.01f, prior.getValue(SkeletonBone.UPPER_CHEST) * 0.05f),
			"UPPER_CHEST",
		)
		assertEquals(prior.getValue(SkeletonBone.UPPER_LEG), result.lengths.getValue(SkeletonBone.UPPER_LEG), 0.04f, "UPPER_LEG")
		assertEquals(prior.getValue(SkeletonBone.LOWER_LEG), result.lengths.getValue(SkeletonBone.LOWER_LEG), 0.05f, "LOWER_LEG")
	}

	@Test
	fun `bent torso frames keep the torso near the prior and report leg uncertainty`() = runTest {
		val settings = buildTestSettings(backgroundScope)
		val prior = realisticDefaultLengths()
		val recording = RealisticRecording(settings, prior, prior, waistTracked = false)
		// Upright squats followed by bent-back squats
		val frames = recording.recording(900) { f, lengths -> protocolPose(0.20f + 0.34f * f, lengths) }

		val result = AutoBone.process(frames, currentLengths = prior, prior = prior)

		// The reconstructed torso no longer biases the fit into the torso bones when the recording
		// is all bent frames and the truth is the prior.
		assertEquals(
			prior.getValue(SkeletonBone.UPPER_CHEST),
			result.lengths.getValue(SkeletonBone.UPPER_CHEST),
			max(0.01f, prior.getValue(SkeletonBone.UPPER_CHEST) * 0.05f),
			"UPPER_CHEST",
		)
		assertEquals(prior.getValue(SkeletonBone.HIPS_WIDTH), result.lengths.getValue(SkeletonBone.HIPS_WIDTH), 0.01f, "HIPS_WIDTH")
		// The legs may move along the weakly determined thigh/shin split, but their uncertainty
		// must honestly cover the deviation.
		for (bone in listOf(SkeletonBone.UPPER_LEG, SkeletonBone.LOWER_LEG)) {
			val deviation = abs(result.lengths.getValue(bone) - prior.getValue(bone))
			val std = result.diagnostics?.posteriorStd?.get(bone) ?: 0f
			assertTrue(deviation <= 2f * std + 0.005f, "$bone moved $deviation m beyond its reported uncertainty $std m")
		}
	}

	@Test
	fun `measured waist trackers let the torso bones be fitted`() = runTest {
		val settings = buildTestSettings(backgroundScope)
		val prior = realisticDefaultLengths()
		val truth = heightMatched(
			prior,
			mapOf(
				SkeletonBone.UPPER_CHEST to 0.93f,
				SkeletonBone.LOWER_CHEST to 1.06f,
				SkeletonBone.UPPER_WAIST to 0.95f,
				SkeletonBone.LOWER_WAIST to 1.08f,
				SkeletonBone.HIP to 1.10f,
				SkeletonBone.UPPER_LEG to 1.05f,
			),
		)
		val recording = RealisticRecording(settings, truth, prior, waistTracked = true)
		val frames = recording.recording(1500)

		val result = AutoBone.process(frames, currentLengths = prior, prior = prior)

		for (bone in listOf(
			SkeletonBone.UPPER_CHEST,
			SkeletonBone.LOWER_CHEST,
			SkeletonBone.UPPER_WAIST,
			SkeletonBone.LOWER_WAIST,
			SkeletonBone.HIP,
			SkeletonBone.UPPER_LEG,
		)) {
			assertEquals(truth.getValue(bone), result.lengths.getValue(bone), max(0.015f, truth.getValue(bone) * 0.04f), bone.name)
		}
	}

	@Test
	fun `tiptoe frames are not used as floor contact`() = runTest {
		val settings = buildTestSettings(backgroundScope)
		val prior = realisticDefaultLengths()
		val recording = RealisticRecording(settings, prior, prior, waistTracked = false)
		val clean = recording.recording(600)
		val tiptoe = recording.recording(600) { f, lengths ->
			val depth = sin(PI.toFloat() * f)
			truePose(
				lengths,
				Quaternion.IDENTITY,
				Quaternion.IDENTITY,
				35f * depth,
				30f * depth,
				ankleLift = 0.05f,
				footPitchL = -45f,
				footPitchR = -45f,
			)
		}

		val result = AutoBone.process(clean + tiptoe, currentLengths = prior, prior = prior)

		for (bone in listOf(SkeletonBone.UPPER_LEG, SkeletonBone.LOWER_LEG, SkeletonBone.UPPER_CHEST)) {
			assertEquals(prior.getValue(bone), result.lengths.getValue(bone), max(0.015f, prior.getValue(bone) * 0.04f), "$bone moved")
		}
	}

	@Test
	fun `arm lengths are recovered from controller positions`() = runTest {
		val settings = buildTestSettings(backgroundScope)
		val prior = realisticDefaultLengths()
		val truth = heightMatched(
			prior,
			mapOf(
				SkeletonBone.SHOULDERS_DISTANCE to 1.10f,
				SkeletonBone.SHOULDERS_WIDTH to 0.92f,
				SkeletonBone.UPPER_ARM to 1.10f,
				SkeletonBone.LOWER_ARM to 0.90f,
			),
		)
		val recording = RealisticRecording(settings, truth, prior, waistTracked = false, armTrackers = true)
		val frames = recording.recording(1500)

		val result = AutoBone.process(frames, currentLengths = prior, prior = prior)

		assertTrue((result.diagnostics?.positionRows ?: 0) > 0)
		for (bone in listOf(
			SkeletonBone.SHOULDERS_DISTANCE,
			SkeletonBone.SHOULDERS_WIDTH,
			SkeletonBone.UPPER_ARM,
			SkeletonBone.LOWER_ARM,
		)) {
			assertEquals(truth.getValue(bone), result.lengths.getValue(bone), max(0.012f, truth.getValue(bone) * 0.06f), bone.name)
		}
	}

	@Test
	fun `controller positions are ignored when the forearm is not tracked`() = runTest {
		val settings = buildTestSettings(backgroundScope)
		val prior = realisticDefaultLengths()
		val truth = heightMatched(prior, mapOf(SkeletonBone.UPPER_ARM to 1.15f, SkeletonBone.LOWER_ARM to 0.85f))
		val recording = RealisticRecording(settings, truth, prior, waistTracked = false, armTrackers = false)
		val frames = recording.recording(1500)

		val result = AutoBone.process(frames, currentLengths = prior, prior = prior)

		assertEquals(0, result.diagnostics?.positionRows)
		for (bone in listOf(SkeletonBone.UPPER_ARM, SkeletonBone.LOWER_ARM, SkeletonBone.SHOULDERS_WIDTH)) {
			assertEquals(prior.getValue(bone), result.lengths.getValue(bone), 0.002f, "$bone should stay at the prior")
		}
	}

	@Test
	fun `controller position outliers do not bias the fit`() = runTest {
		val settings = buildTestSettings(backgroundScope)
		val prior = realisticDefaultLengths()
		val truth = heightMatched(prior, mapOf(SkeletonBone.UPPER_ARM to 1.10f, SkeletonBone.LOWER_ARM to 0.90f))
		val recording = RealisticRecording(settings, truth, prior, waistTracked = false, armTrackers = true)
		val frames = recording.recording(1500).mapIndexed { index, frame ->
			if (index % 17 == 0) redistributeHands(frame, Vector3(0.25f, 0.10f, 0f)) else frame
		}

		val result = AutoBone.process(frames, currentLengths = prior, prior = prior)

		for (bone in listOf(SkeletonBone.UPPER_ARM, SkeletonBone.LOWER_ARM)) {
			assertEquals(truth.getValue(bone), result.lengths.getValue(bone), max(0.015f, truth.getValue(bone) * 0.07f), bone.name)
		}
	}

	@Test
	fun `hip width stays at the prior without pelvis roll`() = runTest {
		val settings = buildTestSettings(backgroundScope)
		val prior = realisticDefaultLengths()
		val truth = heightMatched(prior, mapOf(SkeletonBone.HIPS_WIDTH to 1.15f))
		val recording = RealisticRecording(settings, truth, prior, waistTracked = false)
		val frames = recording.recording(600) { f, lengths -> protocolPose(0.20f + 0.20f * f, lengths) }

		val result = AutoBone.process(frames, currentLengths = prior, prior = prior)

		assertEquals(prior.getValue(SkeletonBone.HIPS_WIDTH), result.lengths.getValue(SkeletonBone.HIPS_WIDTH), 0.012f, "HIPS_WIDTH")
	}

	@Test
	fun `a thigh tracker tilted on one side does not pull the thigh away`() = runTest {
		val settings = buildTestSettings(backgroundScope)
		val prior = realisticDefaultLengths()
		val truth = heightMatched(prior, mapOf(SkeletonBone.UPPER_LEG to 1.06f))
		val expected = truth.getValue(SkeletonBone.UPPER_LEG)
		for (tilt in listOf(-4f, 4f)) {
			val frames = RealisticRecording(settings, truth, prior).recording(1500).map { frame ->
				val bones: BodyPartMap<RecordedBone> = bodyPartMap()
				for ((part, rec) in frame.bones) {
					bones[part] = if (part == BodyPart.LEFT_UPPER_LEG) rec.copy(rotation = rec.rotation * spinX(tilt)) else rec
				}
				AutoBoneFrame(frame.floorLevel, frame.skeletonHeight, bones)
			}

			val result = AutoBone.process(frames, currentLengths = prior, prior = prior)

			val thigh = result.lengths.getValue(SkeletonBone.UPPER_LEG)
			assertTrue(abs(thigh - expected) < 0.015f, "tilt $tilt: UPPER_LEG $thigh, truth $expected, prior ${prior.getValue(SkeletonBone.UPPER_LEG)}")
			assertTrue(requireNotNull(result.diagnostics).stanceRows > 0, "the planted feet must be used")
		}
	}

	@Test
	fun `hip width is recovered with pelvis roll`() = runTest {
		val settings = buildTestSettings(backgroundScope)
		val prior = realisticDefaultLengths()
		val truth = heightMatched(prior, mapOf(SkeletonBone.HIPS_WIDTH to 1.15f))
		val recording = RealisticRecording(settings, truth, prior, waistTracked = false)
		// Upright squats pin the legs, the hula hoop rolls the pelvis and identifies the hip width.
		val frames = recording.recording(1200) { f, lengths ->
			if (f < 0.5f) {
				protocolPose(0.20f + 0.20f * (f / 0.5f), lengths)
			} else {
				protocolPose(0.79f + 0.21f * ((f - 0.5f) / 0.5f), lengths)
			}
		}

		val result = AutoBone.process(frames, currentLengths = prior, prior = prior)

		// Pelvis roll only weakly measures the hip width: it must pull it from the prior towards the
		// truth without overshooting
		val width = result.lengths.getValue(SkeletonBone.HIPS_WIDTH)
		val expected = truth.getValue(SkeletonBone.HIPS_WIDTH)
		assertTrue(width > prior.getValue(SkeletonBone.HIPS_WIDTH) + 0.002f && width < expected + 0.01f, "HIPS_WIDTH $width, truth $expected")
	}

	@Test
	fun `frames with a different floor level are ignored`() = runTest {
		val settings = buildTestSettings(backgroundScope)
		val prior = realisticDefaultLengths()
		val recording = RealisticRecording(settings, prior, prior, waistTracked = false)
		val clean = recording.recording(900)
		val frames = clean.mapIndexed { index, frame ->
			if (index % 3 == 0) frame.copy(floorLevel = frame.floorLevel + 0.05f) else frame
		}

		val result = AutoBone.process(frames, currentLengths = prior, prior = prior)
		val cleanResult = AutoBone.process(clean, currentLengths = prior, prior = prior)

		val used = requireNotNull(result.diagnostics).framesUsed
		val cleanUsed = requireNotNull(cleanResult.diagnostics).framesUsed
		assertEquals(900, result.diagnostics?.framesTotal)
		assertTrue(used in 1..600, "framesUsed=$used should count only the 600 floor-compatible frames")
		assertTrue(used < cleanUsed, "filtered run used $used frames, clean run used $cleanUsed")
		assertEquals(prior.getValue(SkeletonBone.UPPER_LEG), result.lengths.getValue(SkeletonBone.UPPER_LEG), 0.02f, "UPPER_LEG")
	}

	@Test
	fun `fitted height matches the user height`() = runTest {
		val settings = buildTestSettings(backgroundScope)
		val prior = realisticDefaultLengths()
		val truth = heightMatched(prior, mapOf(SkeletonBone.UPPER_LEG to 1.05f, SkeletonBone.UPPER_CHEST to 0.94f))
		val recording = RealisticRecording(settings, truth, prior, waistTracked = false)
		val frames = recording.recording(600)

		val result = AutoBone.process(frames, currentLengths = prior, prior = prior)

		assertEquals(prior.height(), result.height, 0.004f, "height")
	}
}
