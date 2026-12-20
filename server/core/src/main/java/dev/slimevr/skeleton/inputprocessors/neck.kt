package dev.slimevr.skeleton.inputprocessors

import dev.slimevr.skeleton.InputSkeleton
import dev.slimevr.skeleton.SkeletonInputProcessor
import solarxr_protocol.datatypes.BodyPart

/**
 * Guesses the neck rotation when the user has a head tracker but no neck tracker.
 *
 * The skeleton is built from the head down: NECK is a child of HEAD and its tail is where
 * UPPER_CHEST attaches. If the head rotation drove NECK, looking up/down or tilting the head
 * would pivot (and translate) the whole body around the head, moving every tracker sent to the
 * game. Keeping the neck aligned with the upper chest leaves head rotation on the HEAD bone
 * alone, and the body follows the torso rotations that the trackers actually measure.
 */
class NeckInputProcessor : SkeletonInputProcessor {
	override fun process(mutableInputSkeleton: InputSkeleton, skeletonHeight: Float) {
		val neckBone = mutableInputSkeleton[BodyPart.NECK] ?: return
		if (neckBone.isRotationActive) return
		val upperChestRotation = mutableInputSkeleton[BodyPart.UPPER_CHEST]?.rotation ?: return
		if (neckBone.rotation == upperChestRotation) return
		mutableInputSkeleton[BodyPart.NECK] = neckBone.copy(rotation = upperChestRotation)
	}
}
