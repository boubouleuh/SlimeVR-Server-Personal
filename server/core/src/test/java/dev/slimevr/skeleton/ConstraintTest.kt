package dev.slimevr.skeleton

import com.jme3.math.FastMath
import dev.slimevr.quaternionAssertEquals
import io.github.axisangles.ktmath.EulerAngles
import io.github.axisangles.ktmath.EulerOrder
import io.github.axisangles.ktmath.Quaternion
import io.github.axisangles.ktmath.Vector3
import org.junit.jupiter.api.Test
import solarxr_protocol.datatypes.BodyPart
import kotlin.math.sqrt
import kotlin.test.assertEquals

class ConstraintTest {
	@Test
	fun applyLocalOperationTest() {
		val parent = EulerAngles(
			EulerOrder.YZX,
			0f,
			90f,
			0f,
		).toQuaternion()
		val child = EulerAngles(
			EulerOrder.YZX,
			0f,
			0f,
			90f,
		).toQuaternion()
		val childLocal = EulerAngles(
			EulerOrder.YZX,
			0f,
			-90f,
			90f,
		).toQuaternion()

		val newChild = applyLocalOperation(
			parent,
			child,
		) {
			quaternionAssertEquals(childLocal, it, message = "Rotation is not local")
			it
		}
		quaternionAssertEquals(child, newChild, message = "Final global rotation is not equal")
	}

	@Test
	fun decomposeToSwingTwistTest() {
		// Based on Inverse Kinematics – Cyclic Coordinate Descent (CCD) (Ben Kenwright)
		//  https://alogicalmind.com/res/inverse_kinematics_ccd/paper.pdf
		val original = Quaternion(1f, 2f, 3f, 4f).unit()
		val denominator = sqrt((original.w * original.w) + (original.y * original.y))
		val twist = Quaternion(
			w = original.w / denominator,
			x = 0f,
			y = original.y / denominator,
			z = 0f,
		)
		val swing = Quaternion(
			w = denominator,
			x = ((original.w * original.x) + (original.y * original.z)) / denominator,
			y = 0f,
			z = ((original.w * original.z) - (original.x * original.y)) / denominator,
		)

		quaternionAssertEquals(original, swing * twist, message = "Swing x Twist != Original")

		val (testSwing, testTwist) = decomposeToSwingTwist(original, Vector3.NEG_Y)

		quaternionAssertEquals(twist, testTwist, message = "Twist is not equal")
		quaternionAssertEquals(swing, testSwing, message = "Swing is not equal")
	}

	@Test
	fun kneesCanFlexFullyAndAreClampedBeyondTheAnatomicalRange() {
		val knee = BODY_PART_CONSTRAINT_MAP.getValue(BodyPart.LEFT_LOWER_LEG)

		// Heel to butt is around -150 to -160 degrees around the hinge axis and must pass through
		val fullFlexion = Quaternion.rotationAroundXAxis(-160f * FastMath.DEG_TO_RAD)
		quaternionAssertEquals(
			fullFlexion,
			knee.apply(Quaternion.IDENTITY, fullFlexion),
			message = "A full knee flexion was clamped",
		)

		// Cannot hyperextend past 6 degrees
		val hyperextended = knee.apply(Quaternion.IDENTITY, Quaternion.rotationAroundXAxis(20f * FastMath.DEG_TO_RAD))
		assertEquals(6f, hyperextended.angleAboutR(Vector3.POS_X) * FastMath.RAD_TO_DEG, 0.5f)

		// Cannot flex past -165 degrees
		val overFlexed = knee.apply(Quaternion.IDENTITY, Quaternion.rotationAroundXAxis(-176f * FastMath.DEG_TO_RAD))
		assertEquals(-165f, overFlexed.angleAboutR(Vector3.POS_X) * FastMath.RAD_TO_DEG, 0.5f)
	}
}
