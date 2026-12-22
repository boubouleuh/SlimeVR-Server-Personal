package dev.slimevr.autobone

import dev.slimevr.skeleton.bodyPartMap
import io.github.axisangles.ktmath.Quaternion
import io.github.axisangles.ktmath.Vector3
import solarxr_protocol.datatypes.BodyPart
import java.nio.file.Files
import kotlin.test.Test
import kotlin.test.assertEquals

class AutoBoneRecordingFileTest {
	@Test
	fun `round trips a recording`() {
		val bones = bodyPartMap<RecordedBone>()
		bones[BodyPart.HEAD] = RecordedBone(
			rotation = Quaternion.rotationAroundXAxis(0.3f),
			acceleration = Vector3(0.1f, -0.2f, 0.3f),
			position = Vector3(0f, 1.6f, 0.05f),
			isRotationActive = true,
			isAccelerationActive = false,
			isPositionActive = true,
		)
		bones[BodyPart.HIP] = RecordedBone(
			rotation = Quaternion(0.5f, 0.5f, 0.5f, 0.5f),
			acceleration = Vector3.ZERO,
			position = null,
			isRotationActive = true,
			isAccelerationActive = true,
			isPositionActive = false,
		)
		bones[BodyPart.LEFT_FOOT] = RecordedBone(
			rotation = Quaternion.IDENTITY,
			acceleration = Vector3(1f, 2f, 3f),
			position = null,
			isRotationActive = false,
			isAccelerationActive = true,
			isPositionActive = false,
		)
		val frames = listOf(
			AutoBoneFrame(floorLevel = -0.03f, skeletonHeight = 1.6f, bones = bones),
			AutoBoneFrame(floorLevel = -0.03f, skeletonHeight = 1.6f, bones = bodyPartMap()),
		)

		val directory = Files.createTempDirectory("autobone-recording")
		val file = directory.resolve("recording.jsonl.gz")
		try {
			AutoBoneRecordingFile.write(frames, file)
			val read = AutoBoneRecordingFile.read(file)
			assertEquals(frames.size, read.size)
			assertEquals(frames[0], read[0])
			assertEquals(frames[1], read[1])
		} finally {
			Files.deleteIfExists(file)
			Files.deleteIfExists(directory)
		}
	}
}
