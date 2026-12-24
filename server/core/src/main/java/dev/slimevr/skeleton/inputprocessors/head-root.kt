package dev.slimevr.skeleton.inputprocessors

import dev.slimevr.config.Settings
import dev.slimevr.skeleton.InputSkeleton
import dev.slimevr.skeleton.SkeletonInputProcessor
import io.github.axisangles.ktmath.Quaternion
import io.github.axisangles.ktmath.Vector3
import solarxr_protocol.datatypes.BodyPart

// In the head frame (+X right, +Y up, +Z backward), the neck joint sits below and behind the
// HMD (whose reported position is roughly between the eyes). Rotating this vector with the head
// cancels the arc the HMD describes when the head rotates.
private val NECK_PIVOT = Vector3(0f, -0.08f, 0.10f)

// Default offset from the HMD to the HEAD bone origin (centre of the head), the same as the
// driver's default head bone offset.
val DEFAULT_HEAD_BONE_OFFSET = Vector3(0f, 0f, 0.10f)

/**
 * Anchors the skeleton root to the neck instead of the HMD position.
 *
 * The skeleton is rooted at the HEAD bone, fed the HMD position plus the configured head bone
 * offset. When the head rotates, the HMD moves in an arc around the neck, which would otherwise
 * drag the whole body up/down/left/right. This processor places the root at the neck joint (a
 * rigid offset from the HMD in the head frame) plus the head bone origin relative to the neck,
 * carried by the torso: rotating only the head leaves the body in place, while bending over or
 * lying down rotates the head origin with the body instead of leaving it floating in a fixed
 * world direction.
 */
class HeadRootProcessor(
	private val settings: Settings,
	/** Offset of the HEAD bone from the HMD in the head frame, as applied to the head position. */
	private val headBoneOffset: () -> Vector3 = { Vector3.ZERO },
) : SkeletonInputProcessor {
	override fun process(mutableInputSkeleton: InputSkeleton, skeletonHeight: Float) {
		val head = mutableInputSkeleton[BodyPart.HEAD] ?: return
		val headBonePosition = head.position ?: return
		if (!head.isPositionActive || settings.context.state.value.data.skeletonConfig.toggles.mocapMode) return

		val offset = headBoneOffset()
		val hmdPosition = headBonePosition - head.rotation.sandwich(offset)
		val neckPosition = hmdPosition + head.rotation.sandwich(NECK_PIVOT)
		val torsoRotation = headRootTorsoRotation(mutableInputSkeleton) ?: head.rotation
		val newRoot = neckPosition + torsoRotation.sandwich(offset - NECK_PIVOT)

		if (newRoot != head.position) {
			mutableInputSkeleton[BodyPart.HEAD] = head.copy(position = newRoot)
		}
	}
}

private val TORSO_PARTS = arrayOf(BodyPart.UPPER_CHEST, BodyPart.HIP)

/** Rotation the torso root is anchored to: upper chest if measured, else hip, else null. */
internal fun headRootTorsoRotation(inputs: InputSkeleton): Quaternion? {
	for (part in TORSO_PARTS) {
		val bone = inputs[part] ?: continue
		if (bone.isRotationActive) return bone.rotation
	}
	return null
}
