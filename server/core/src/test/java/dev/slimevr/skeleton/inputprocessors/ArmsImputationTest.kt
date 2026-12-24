package dev.slimevr.skeleton.inputprocessors

import dev.slimevr.skeleton.DEFAULT_SKELETON_STATE
import dev.slimevr.skeleton.InputSkeleton
import dev.slimevr.skeleton.bodyPartMap
import io.github.axisangles.ktmath.Quaternion
import solarxr_protocol.datatypes.BodyPart
import kotlin.math.abs
import kotlin.test.Test
import kotlin.test.assertTrue

class ArmsImputationTest {
	@Test
	fun `imputed shoulder ignores the sign of its source quaternions`() {
		val rotation = Quaternion.rotationAroundZAxis(1.0f)
		val inputs: InputSkeleton = bodyPartMap()
		inputs.putAll(DEFAULT_SKELETON_STATE.boneInputs)
		// q and -q are the same rotation: a plain weighted sum would nearly cancel them out
		inputs[BodyPart.LEFT_UPPER_ARM] = inputs.getValue(BodyPart.LEFT_UPPER_ARM).copy(rotation = rotation, isRotationActive = true)
		inputs[BodyPart.UPPER_CHEST] = inputs.getValue(BodyPart.UPPER_CHEST).copy(rotation = -rotation, isRotationActive = true)

		ArmsInputProcessor().process(inputs, 1.6f)

		val shoulder = inputs.getValue(BodyPart.LEFT_SHOULDER).rotation
		assertTrue(abs(shoulder.dot(rotation)) > 0.999f, "shoulder is $shoulder, expected $rotation")
	}
}
