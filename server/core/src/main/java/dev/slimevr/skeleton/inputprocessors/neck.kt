package dev.slimevr.skeleton.inputprocessors

import dev.slimevr.skeleton.InputSkeleton
import dev.slimevr.skeleton.SkeletonInputProcessor
import io.github.axisangles.ktmath.Quaternion
import io.github.axisangles.ktmath.Vector3
import solarxr_protocol.datatypes.BodyPart

// Neck bends less when looking up
private const val UP_RATIO = 0.74f

// Neck bends more when looking down.
private const val DOWN_RATIO = 1.25f

/**
 * How far the head root has to move so that rotating the neck bone to [neckRotation] instead of
 * [torsoRotation] leaves the upper chest where the torso puts it.
 */
internal fun neckRootShift(torsoRotation: Quaternion, neckRotation: Quaternion, neckOffset: Vector3): Vector3 = torsoRotation.sandwich(neckOffset) - neckRotation.sandwich(neckOffset)

/**
 * Guesses the neck rotation when the user has a head tracker but no neck tracker.
 *
 * The skeleton is rooted at the HEAD bone and the neck bone hangs from it, so rotating NECK moves
 * the whole torso. The neck follows part of the head's rotation relative to the chest, and the
 * head root is shifted by the opposite amount so the torso stays anchored where the body trackers
 * put it: the neck bends visually without moving the body.
 */
class NeckInputProcessor : SkeletonInputProcessor {
	override fun process(mutableInputSkeleton: InputSkeleton, skeletonHeight: Float) {
		val neckBone = mutableInputSkeleton[BodyPart.NECK] ?: return
		if (neckBone.isRotationActive) return
		val upperChestRotation = mutableInputSkeleton[BodyPart.UPPER_CHEST]?.rotation ?: return
		val head = mutableInputSkeleton[BodyPart.HEAD] ?: return
		val headRotation = head.rotation

		// Work with the rotation delta to avoid axes being ambiguous
		// The neck cannot bend past 180°, so always take the short way: with q on one side and -q on
		// the other, raising the delta to a power would turn the long way around.
		val delta = (upperChestRotation.inv() * headRotation).twinNearest(Quaternion.IDENTITY)

		// Decompose the delta into its twist (forward) and swing (remaining/sides) along the x-axis
		val projectedForward = delta.project(Vector3.POS_X)
		val scaledDelta = if (projectedForward.lenSq() < 1e-8f) {
			// Pure side/yaw rotation: there is no forward bend to scale
			delta
		} else {
			val forward = projectedForward.unit()
			val side = delta / forward
			// Get the ratio depending on if the user is looking down or up
			val ratio = if (forward.x < 0f) DOWN_RATIO else UP_RATIO
			side * forward.pow(ratio)
		}
		val newRotation = upperChestRotation * scaledDelta

		// Keep the upper chest (and everything below it) where the torso rotation puts it: the
		// head root compensates for the neck rotating instead of the body swinging around the head.
		val headPosition = head.position
		if (headPosition != null) {
			val torsoRotation = headRootTorsoRotation(mutableInputSkeleton) ?: headRotation
			val rootDelta = neckRootShift(torsoRotation, newRotation, neckBone.offset)
			mutableInputSkeleton[BodyPart.HEAD] = head.copy(position = headPosition + rootDelta)
		}
		mutableInputSkeleton[BodyPart.NECK] = neckBone.copy(rotation = newRotation)
	}
}
