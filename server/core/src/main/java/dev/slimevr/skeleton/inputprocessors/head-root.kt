package dev.slimevr.skeleton.inputprocessors

import dev.slimevr.config.Settings
import dev.slimevr.skeleton.InputSkeleton
import dev.slimevr.skeleton.ResettableSkeletonProcessor
import dev.slimevr.skeleton.SkeletonInputProcessor
import io.github.axisangles.ktmath.Vector3
import solarxr_protocol.datatypes.BodyPart
import solarxr_protocol.rpc.ResetType

// In the head frame (+X right, +Y up, +Z backward), the neck joint sits below and behind the
// HMD (whose reported position is roughly between the eyes). Rotating this vector with the head
// cancels the arc the HMD describes when the head rotates.
private val NECK_PIVOT = Vector3(0f, -0.08f, 0.10f)

// The skeleton root is the centre of the head, a little behind the eyes. Seeding the root there
// keeps the body from riding forward relative to the HMD.
private val CENTRE_OF_HEAD = Vector3(0f, 0f, 0.10f)

/**
 * Anchors the skeleton root to the neck instead of the HMD position.
 *
 * The skeleton is rooted at the HEAD bone, fed the HMD position. When the head rotates, the HMD
 * moves in an arc around the neck, which would otherwise drag the whole body up/down/left/right.
 * This processor tracks a neck-pivot anchor and applies only its frame-to-frame delta to the
 * root, so the body follows the HMD's translation (walking) while ignoring the rotation-induced
 * arc. No constant vertical offset is ever applied, so the floor level stays correct.
 */
class HeadRootProcessor(private val settings: Settings) :
	SkeletonInputProcessor,
	ResettableSkeletonProcessor {
	private var lastAnchor: Vector3? = null
	private var root: Vector3? = null

	override fun process(mutableInputSkeleton: InputSkeleton, skeletonHeight: Float) {
		val head = mutableInputSkeleton[BodyPart.HEAD] ?: return
		val hmdPosition = head.position ?: return
		if (!head.isPositionActive || settings.context.state.value.data.skeletonConfig.toggles.mocapMode) {
			reset(ResetType.FULL)
			return
		}

		val anchor = hmdPosition + head.rotation.sandwich(NECK_PIVOT)
		val previousAnchor = lastAnchor
		val previousRoot = root
		lastAnchor = anchor

		val newRoot = if (previousRoot == null || previousAnchor == null) {
			hmdPosition + head.rotation.sandwich(CENTRE_OF_HEAD)
		} else {
			previousRoot + (anchor - previousAnchor)
		}
		root = newRoot

		if (newRoot != head.position) {
			mutableInputSkeleton[BodyPart.HEAD] = head.copy(position = newRoot)
		}
	}

	override fun reset(resetType: ResetType) {
		lastAnchor = null
		root = null
	}
}
