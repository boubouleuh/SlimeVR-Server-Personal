package dev.slimevr.autobone

import dev.slimevr.skeleton.bodyPartMap
import io.github.axisangles.ktmath.Vector3
import solarxr_protocol.datatypes.BodyPart
import solarxr_protocol.rpc.SkeletonBone
import kotlin.math.abs
import kotlin.math.acos
import kotlin.math.max

/** The torso bones the spine processor interpolates, top to bottom. */
private val SPINE_CHAIN = listOf(
	BodyPart.UPPER_CHEST to SkeletonBone.UPPER_CHEST,
	BodyPart.LOWER_CHEST to SkeletonBone.LOWER_CHEST,
	BodyPart.UPPER_WAIST to SkeletonBone.UPPER_WAIST,
	BodyPart.LOWER_WAIST to SkeletonBone.LOWER_WAIST,
	BodyPart.HIP to SkeletonBone.HIP,
)

/**
 * Largest bend across an unmeasured torso run that the foot contacts tolerate; past it the
 * reconstructed torso height is too unreliable.
 */
private const val MAX_IMPUTED_TORSO_BEND = 30.0 * Math.PI / 180.0

/**
 * Share of the torso length that is taken as height uncertainty when the torso is horizontal. A
 * leaning back does not stay as rigid as the skeleton model: it curves, and its projected height
 * drifts from the straight bone chain.
 */
private const val LEAN_UNCERTAINTY = 0.5f

internal class EffectiveTorso(
	val frame: AutoBoneFrame,
	/** Height uncertainty (meters) of the head-to-hip span in this frame. */
	val heightNoise: Float,
	/** Whether the torso is known well enough for the foot contacts to mean anything. */
	val usable: Boolean,
)

/**
 * Rebuilds the rotations of unmeasured torso bones from the measured bones around them, instead of
 * using the recorded imputed ones: the spine processor pulls the imputed waist towards the leg
 * rotations, which would bias the fit. Also returns how uncertain the torso height is.
 */
internal fun effectiveTorso(frame: AutoBoneFrame, prior: Map<SkeletonBone, Float>): EffectiveTorso {
	val active = BooleanArray(SPINE_CHAIN.size) { frame.bones[SPINE_CHAIN[it].first]?.isRotationActive == true }
	val outBones = bodyPartMap<RecordedBone>()
	for ((part, rec) in frame.bones) outBones[part] = rec

	var imputationNoise = 0f
	var usable = active.any { it }
	var i = 0
	while (i < SPINE_CHAIN.size) {
		if (active[i]) {
			i++
			continue
		}
		val runStart = i
		while (i < SPINE_CHAIN.size && !active[i]) i++
		val topIndex = runStart - 1
		val bottomIndex = i
		if (topIndex < 0 || bottomIndex >= SPINE_CHAIN.size) {
			// A run touching the chest or the hip has no measured rotation on one side, so it cannot
			// be reconstructed. Trusting it would let a missing tracker drag the whole fit.
			usable = false
			continue
		}

		val topRot = frame.bones[SPINE_CHAIN[topIndex].first]?.rotation ?: continue
		val bottomRot = frame.bones[SPINE_CHAIN[bottomIndex].first]?.rotation ?: continue

		// Spread the bend evenly over the unmeasured joints (a spine bends roughly equally per joint)
		val jointSpan = (bottomIndex - topIndex).toFloat()
		var runLength = 0f
		for (k in runStart until bottomIndex) {
			val (part, bone) = SPINE_CHAIN[k]
			runLength += prior.getValue(bone)
			val rec = frame.bones[part] ?: continue
			outBones[part] = rec.copy(rotation = topRot.interpR(bottomRot, (k - topIndex) / jointSpan))
		}

		val topDown = topRot.sandwich(Vector3(0f, -1f, 0f)).y
		val bottomDown = bottomRot.sandwich(Vector3(0f, -1f, 0f)).y
		imputationNoise += 0.5f * runLength * abs(topDown - bottomDown)

		val bend = 2.0 * acos(abs(topRot.dot(bottomRot)).coerceIn(0f, 1f).toDouble())
		if (bend > MAX_IMPUTED_TORSO_BEND) usable = false
	}

	val torsoLength = SPINE_CHAIN.sumOf { prior.getValue(it.second).toDouble() }.toFloat()
	var lean = 0f
	for ((part, _) in SPINE_CHAIN) {
		val rec = frame.bones[part]?.takeIf { it.isRotationActive } ?: continue
		lean = max(lean, 1f - verticality(rec))
	}
	val leanNoise = LEAN_UNCERTAINTY * torsoLength * lean

	return EffectiveTorso(
		AutoBoneFrame(frame.floorLevel, frame.skeletonHeight, outBones),
		imputationNoise + leanNoise,
		usable,
	)
}
