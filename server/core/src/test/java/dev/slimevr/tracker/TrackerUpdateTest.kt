package dev.slimevr.tracker

import dev.slimevr.tracker.behaviours.TrackerRotationRefreshBehaviour
import io.github.axisangles.ktmath.Quaternion
import io.github.axisangles.ktmath.Vector3
import solarxr_protocol.datatypes.BodyPart
import kotlin.test.Test
import kotlin.test.assertEquals

class TrackerUpdateTest {
	@Test
	fun `an acceleration only update does not consume a pending recalibration`() {
		val reference = -Quaternion.IDENTITY
		val pending = Tracker.DEFAULT_STATE.copy(rotationDirty = true, lastReference = reference)

		val updated = reduce(pending, TrackerActions.SetRotation(acceleration = Vector3.POS_Y))

		assertEquals(true, updated.rotationDirty)
		assertEquals(reference, updated.lastReference)
	}

	@Test
	fun `recalibrating does not apply the bone offset twice`() {
		val state = Tracker.DEFAULT_STATE.copy(
			bodyPart = BodyPart.HEAD,
			boneOffsets = mapOf(BodyPart.HEAD to Vector3(0f, 0f, 0.1f)),
		)
		val moved = reduce(state, TrackerActions.SetRotation(rotation = Quaternion.IDENTITY, position = Vector3.POS_Y))

		val refreshed = reduce(moved, TrackerRotationRefreshBehaviour.getRotationRefreshAction(moved))

		assertEquals(moved.position, refreshed.position)
		assertEquals(moved.rawPosition, refreshed.rawPosition)
	}
}
