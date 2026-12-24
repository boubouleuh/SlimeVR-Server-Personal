package dev.slimevr.autobone

import io.github.axisangles.ktmath.Vector3
import solarxr_protocol.datatypes.BodyPart
import kotlin.math.abs
import kotlin.math.asin
import kotlin.math.roundToInt

// Which frames of a recording are worth fitting, and how much each one can be trusted.

/** Ankle body part to the foot tracker whose acceleration tells whether it is planted. */
internal val FEET = arrayOf(
	BodyPart.LEFT_LOWER_LEG to BodyPart.LEFT_FOOT,
	BodyPart.RIGHT_LOWER_LEG to BodyPart.RIGHT_FOOT,
)

/** The thigh measuring the same leg as each ankle of [FEET]. */
private val THIGH_OF_ANKLE = mapOf(
	BodyPart.LEFT_LOWER_LEG to BodyPart.LEFT_UPPER_LEG,
	BodyPart.RIGHT_LOWER_LEG to BodyPart.RIGHT_UPPER_LEG,
)

private val LEG_PARTS = listOf(
	BodyPart.LEFT_UPPER_LEG,
	BodyPart.LEFT_LOWER_LEG,
	BodyPart.RIGHT_UPPER_LEG,
	BodyPart.RIGHT_LOWER_LEG,
)

private val TORSO_AND_LEG_PARTS = listOf(BodyPart.UPPER_CHEST, BodyPart.HIP) + LEG_PARTS

private val ARM_POSE_PARTS = listOf(
	BodyPart.UPPER_CHEST,
	BodyPart.LEFT_UPPER_ARM,
	BodyPart.LEFT_LOWER_ARM,
	BodyPart.RIGHT_UPPER_ARM,
	BodyPart.RIGHT_LOWER_ARM,
)

/** Acceleration (m/s²) at which a foot's planted weight drops to one half. */
private const val PLANTED_ACCELERATION = 0.5f

/** Contacts below this weight are not used. */
internal const val MIN_CONTACT_WEIGHT = 0.05

/** Foot tilt at which the ankle is only half trusted to sit at floor level. */
private const val FOOT_FLAT_TOLERANCE = 10f * (Math.PI.toFloat() / 180f)

/** Frames whose floor level differs more than this from the median were recorded after a reset. */
private const val FLOOR_LEVEL_TOLERANCE = 0.01f

/** Size of a pose bin, both for segment verticality and for the head height in meters. */
private const val POSE_BIN = 0.05f

/**
 * Refuses recordings where a leg tracker is missing for most of the time: an inactive rotation is
 * an imputation (or a frozen identity), and foot contacts computed through it are meaningless.
 */
internal fun checkLegTrackers(frames: List<AutoBoneFrame>) {
	val lost = LEG_PARTS.filter { part ->
		frames.count { it.bones[part]?.isRotationActive == true } * 2 < frames.size
	}
	check(lost.isEmpty()) {
		"AutoBone needs trackers on both thighs and both shins, but these were not tracking: " +
			lost.joinToString { it.name }
	}
}

/** Frames with a measured head position, recorded with the same floor level. */
internal fun usableFrames(frames: List<AutoBoneFrame>): List<AutoBoneFrame> {
	val medianFloor = medianFloorLevel(frames)
	return frames.filter { frame ->
		val head = frame.bones[BodyPart.HEAD]
		abs(frame.floorLevel - medianFloor) <= FLOOR_LEVEL_TOLERANCE &&
			head != null &&
			head.isPositionActive &&
			head.position != null
	}
}

internal fun medianFloorLevel(frames: List<AutoBoneFrame>): Float = frames.map { it.floorLevel }.sorted()[frames.size / 2]

/** Whether the foot-floor contact of the leg ending at [ankle] only relies on tracked rotations. */
internal fun legMeasured(frame: AutoBoneFrame, ankle: BodyPart): Boolean = frame.bones[ankle]?.isRotationActive == true &&
	frame.bones[THIGH_OF_ANKLE.getValue(ankle)]?.isRotationActive == true

/**
 * One frame per distinct torso and leg pose, the one with the best foot contact. A recording holds
 * 50 samples per second, so without this a pose held for a few seconds would count as hundreds of
 * independent measurements and drown the few squats that identify the leg lengths.
 */
internal fun distinctLegPoses(frames: List<AutoBoneFrame>): List<AutoBoneFrame> = distinctPoses(frames, TORSO_AND_LEG_PARTS, ::footContactQuality)

/** One frame per distinct arm pose, for the positional (controller) measurements. */
internal fun distinctArmPoses(frames: List<AutoBoneFrame>): List<AutoBoneFrame> = distinctPoses(frames, ARM_POSE_PARTS) { 0.0 }

private fun distinctPoses(
	frames: List<AutoBoneFrame>,
	parts: List<BodyPart>,
	quality: (AutoBoneFrame) -> Double,
): List<AutoBoneFrame> {
	val best = LinkedHashMap<List<Int>, Pair<AutoBoneFrame, Double>>()
	for (frame in frames) {
		val key = ArrayList<Int>(parts.size + 1)
		val headY = frame.bones[BodyPart.HEAD]?.position?.y ?: 0f
		key.add((headY / POSE_BIN).roundToInt())
		for (part in parts) {
			val rec = frame.bones[part]?.takeIf { it.isRotationActive }
			key.add(if (rec == null) Int.MIN_VALUE else (verticality(rec) / POSE_BIN).roundToInt())
		}
		val score = quality(frame)
		val current = best[key]
		if (current == null || score > current.second) best[key] = frame to score
	}
	return best.values.map { it.first }
}

/** 1 for a segment pointing straight down, 0 for a horizontal one. */
internal fun verticality(rec: RecordedBone): Float = -rec.rotation.sandwich(Vector3(0f, -1f, 0f)).y

/** Total quality of both feet's contacts. */
private fun footContactQuality(frame: AutoBoneFrame): Double = FEET.sumOf { (ankle, foot) ->
	if (legMeasured(frame, ankle)) footContactWeight(frame, ankle, foot) else 0.0
}

/** How likely the sole is flat on the floor, in [0, 1]. */
internal fun footContactWeight(frame: AutoBoneFrame, ankle: BodyPart, foot: BodyPart): Double {
	val planted = plantedWeight(frame, foot, ankle)
	val flat = footFlatWeight(frame, foot)
	return if (planted < MIN_CONTACT_WEIGHT || flat < MIN_CONTACT_WEIGHT) 0.0 else planted * flat
}

/** 1 when the foot is still, dropping as it accelerates. */
private fun plantedWeight(frame: AutoBoneFrame, foot: BodyPart, lowerLeg: BodyPart): Double {
	val rec = frame.bones[foot]?.takeIf { it.isAccelerationActive }
		?: frame.bones[lowerLeg]?.takeIf { it.isAccelerationActive }
		?: return 1.0
	val ratio = (rec.acceleration.len() / PLANTED_ACCELERATION).toDouble()
	return 1.0 / (1.0 + ratio * ratio)
}

/** 1 when the recorded foot is flat, dropping as it tilts. */
private fun footFlatWeight(frame: AutoBoneFrame, footPart: BodyPart): Double {
	val rec = frame.bones[footPart] ?: return 1.0
	if (!rec.isRotationActive) return 1.0
	val direction = rec.rotation.sandwich(Vector3(0f, 0f, -1f))
	val pitch = asin(direction.y.coerceIn(-1f, 1f))
	val normalized = (pitch / FOOT_FLAT_TOLERANCE).toDouble()
	return 1.0 / (1.0 + normalized * normalized)
}
