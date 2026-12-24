package dev.slimevr.skeleton.inputprocessors

import dev.slimevr.skeleton.DEFAULT_SKELETON_STATE
import dev.slimevr.skeleton.mutateCopy
import io.github.axisangles.ktmath.Quaternion
import io.github.axisangles.ktmath.Vector3
import solarxr_protocol.datatypes.BodyPart
import kotlin.math.abs
import kotlin.test.Test
import kotlin.test.assertTrue

class NeckPolarityTest {
	/** q and -q are the same head rotation, so both must give the same neck. */
	@Test
	fun `neck does not depend on the quaternion sign of the head`() {
		val head = Quaternion.fromRotationVector(Vector3(-0.6f, 0.3f, 0f))

		fun neck(headRotation: Quaternion): Quaternion {
			val inputs = DEFAULT_SKELETON_STATE.boneInputs.mutateCopy {
				it[BodyPart.HEAD] = it[BodyPart.HEAD]!!.copy(rotation = headRotation)
			}
			NeckInputProcessor().process(inputs, DEFAULT_SKELETON_STATE.skeletonHeight)
			return inputs[BodyPart.NECK]!!.rotation
		}

		val expected = neck(head)
		val actual = neck(-head)

		assertTrue(abs(expected.dot(actual)) > 0.9999f, "expected $expected, got $actual")
	}
}
