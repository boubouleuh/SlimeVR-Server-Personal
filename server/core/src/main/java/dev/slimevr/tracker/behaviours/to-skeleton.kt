package dev.slimevr.tracker.behaviours

import dev.slimevr.skeleton.SkeletonActions
import dev.slimevr.tracker.Tracker
import dev.slimevr.tracker.TrackerActions
import dev.slimevr.tracker.TrackerBehaviour
import dev.slimevr.tracker.TrackerState
import dev.slimevr.util.isActive
import dev.slimevr.util.isPresent
import io.github.axisangles.ktmath.Vector3
import kotlinx.coroutines.ExperimentalCoroutinesApi
import kotlinx.coroutines.flow.distinctUntilChanged
import kotlinx.coroutines.flow.filter
import kotlinx.coroutines.flow.flatMapLatest
import kotlinx.coroutines.flow.launchIn
import kotlinx.coroutines.flow.onEach
import solarxr_protocol.datatypes.BodyPart

/**
 * Position this tracker contributes to the skeleton.
 *
 * HEAD is the root of the FK chain, so it must stay at the raw HMD position. The tracker's
 * `position` includes the eye-to-head-centre bone offset rotated by the head attitude; feeding
 * that to the root would translate the whole body whenever the head pitches or yaws.
 */
internal fun TrackerState.skeletonBonePosition(bodyPart: BodyPart): Vector3? = if (bodyPart == BodyPart.HEAD) rawPosition ?: position else position

class TrackerToSkeletonBehaviour : TrackerBehaviour {
	var lastBodyPartSent: BodyPart? = null

	@OptIn(ExperimentalCoroutinesApi::class)
	override fun observe(receiver: Tracker) {
		receiver.context.state
			.distinctUntilChanged { old, new -> old.status == new.status && old.bodyPart == new.bodyPart }
			.onEach { _ ->
				// Tell the skeleton the tracker has stopped sending data to the last bone it was sending data to.
				lastBodyPartSent?.let {
					val trackerState = receiver.context.state.value
					if (!isPresent(trackerState.status) || trackerState.bodyPart != lastBodyPartSent) {
						receiver.appContext.skeleton.context.dispatch(
							SkeletonActions.DisableBone(it),
						)
						lastBodyPartSent = null
					}
				}
			}
			.flatMapLatest { _ ->
				// We only want trackers that are assigned to a BodyPart and are active
				val activeState = receiver.context.state
					.filter { it.bodyPart != null && it.status.isActive() }

				activeState
					.distinctUntilChanged { old, new ->
						old.rotation == new.rotation &&
							old.acceleration == new.acceleration &&
							old.position == new.position &&
							old.rawPosition == new.rawPosition &&
							old.pendingSkeletonResets == new.pendingSkeletonResets
					}
					.onEach { trackerState ->
						trackerState.bodyPart?.let { bodyPart ->
							val pendingResets = trackerState.pendingSkeletonResets
							val bonePoseActions = SkeletonActions.SetBonePose(
								bodyPart,
								trackerState.rotation,
								trackerState.acceleration,
								trackerState.skeletonBonePosition(bodyPart),
							)

							// Send bone data + resets (if any, to prevent allocation)
							if (pendingResets.isEmpty()) {
								receiver.appContext.skeleton.context.dispatch(bonePoseActions)
							} else {
								receiver.appContext.skeleton.context.dispatchAll(
									listOf(bonePoseActions) + pendingResets.map { SkeletonActions.RequestProcessorReset(it) },
								)
								receiver.context.dispatch(TrackerActions.ClearPendingSkeletonResets(pendingResets.size))
							}

							lastBodyPartSent = trackerState.bodyPart
						}
					}
			}
			.launchIn(receiver.context.scope)
	}
}
