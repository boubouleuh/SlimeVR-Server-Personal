package dev.slimevr.autobone

import io.github.axisangles.ktmath.Vector3
import solarxr_protocol.datatypes.BodyPart
import java.util.Collections
import java.util.IdentityHashMap
import kotlin.math.abs
import kotlin.math.acos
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

/** Smoothed acceleration (m/s²) above which a foot is not considered planted for a whole stance. */
private const val STANCE_ACCELERATION = 0.6

/** Smoothed rotation between two frames (radians, 20 ms) above which a foot is stepping or pivoting. */
private const val STANCE_ROTATION = 0.007

/** Frames on each side used for smoothing, also dropped from both ends of a stance. */
private const val STANCE_MARGIN = 2

/** Shortest stance, in frames (0.4 s). */
private const val MIN_STANCE_FRAMES = 20

/** The distinct poses of a period where the foot of the leg ending at [ankle] did not move. */
internal class Stance(val ankle: BodyPart, val frames: List<AutoBoneFrame>)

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

/**
 * The periods where one foot stayed planted. [frames] is the whole recording in order; frames that
 * are not in [usable] end a stance. Needs a foot tracker: a shin moves even when its foot does not.
 */
internal fun stances(frames: List<AutoBoneFrame>, usable: List<AutoBoneFrame>): List<Stance> {
	val usableSet = Collections.newSetFromMap(IdentityHashMap<AutoBoneFrame, Boolean>()).apply { addAll(usable) }
	return FEET.flatMap { (ankle, foot) ->
		val acceleration = DoubleArray(frames.size)
		val rotation = DoubleArray(frames.size)
		val valid = BooleanArray(frames.size)
		for (i in frames.indices) {
			val rec = frames[i].bones[foot] ?: continue
			valid[i] = rec.isRotationActive && rec.isAccelerationActive && legMeasured(frames[i], ankle) && frames[i] in usableSet
			acceleration[i] = rec.acceleration.len().toDouble()
			val previous = frames.getOrNull(i - 1)?.bones?.get(foot) ?: continue
			rotation[i] = 2.0 * acos(abs(previous.rotation.dot(rec.rotation)).coerceIn(0f, 1f).toDouble())
		}

		val result = ArrayList<Stance>()
		var start = 0
		for (i in 0..frames.size) {
			val still = i < frames.size &&
				valid[i] &&
				smoothed(acceleration, i) < STANCE_ACCELERATION &&
				smoothed(rotation, i) < STANCE_ROTATION
			if (still) continue
			if (i - start >= MIN_STANCE_FRAMES) {
				val period = frames.subList(start + STANCE_MARGIN, i - STANCE_MARGIN)
				val leg = listOf(BodyPart.UPPER_CHEST, BodyPart.HIP, THIGH_OF_ANKLE.getValue(ankle), ankle)
				result.add(Stance(ankle, distinctPoses(period, leg) { 0.0 }))
			}
			start = i + 1
		}
		result
	}
}

private fun smoothed(values: DoubleArray, center: Int): Double {
	val range = maxOf(0, center - STANCE_MARGIN)..minOf(values.lastIndex, center + STANCE_MARGIN)
	return range.sumOf { values[it] } / (range.last - range.first + 1)
}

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
