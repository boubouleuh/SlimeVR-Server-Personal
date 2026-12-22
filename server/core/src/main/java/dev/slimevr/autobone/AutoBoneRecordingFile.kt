package dev.slimevr.autobone

import dev.slimevr.diagnostics.TrackingTrace
import dev.slimevr.skeleton.bodyPartMap
import io.github.axisangles.ktmath.Quaternion
import io.github.axisangles.ktmath.Vector3
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonArray
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.JsonPrimitive
import kotlinx.serialization.json.buildJsonArray
import kotlinx.serialization.json.buildJsonObject
import kotlinx.serialization.json.float
import kotlinx.serialization.json.int
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import kotlinx.serialization.json.put
import solarxr_protocol.datatypes.BodyPart
import java.io.FileOutputStream
import java.nio.charset.StandardCharsets
import java.nio.file.Files
import java.nio.file.Path
import java.nio.file.Paths
import java.time.LocalDateTime
import java.time.format.DateTimeFormatter
import java.util.zip.GZIPInputStream
import java.util.zip.GZIPOutputStream
import kotlin.io.path.createDirectories

/**
 * Reads and writes [AutoBoneFrame] recordings as gzipped JSON lines, so a real recording can be
 * replayed offline and checked against changes to the fit.
 */
object AutoBoneRecordingFile {
	const val VERSION = 1
	private val STAMP_FORMAT = DateTimeFormatter.ofPattern("yyyy-MM-dd_HH-mm-ss")

	/** Directory the recordings are saved to next to the tracking traces (or under `logs`). */
	fun defaultDirectory(): Path = (TrackingTrace.outputDirectory?.parent ?: Paths.get("logs")).resolve("autobone")

	fun newFile(directory: Path = defaultDirectory()): Path {
		val stamp = LocalDateTime.now().format(STAMP_FORMAT)
		return directory.resolve("autobone_$stamp.jsonl.gz")
	}

	fun write(frames: List<AutoBoneFrame>, file: Path) {
		file.parent?.createDirectories()
		GZIPOutputStream(FileOutputStream(file.toFile()), 8192).bufferedWriter(StandardCharsets.UTF_8).use { writer ->
			writer.write("{\"type\":\"autobone\",\"version\":$VERSION}")
			writer.newLine()
			for (frame in frames) {
				writer.write(frameJson(frame).toString())
				writer.newLine()
			}
		}
	}

	fun read(file: Path): List<AutoBoneFrame> {
		val frames = ArrayList<AutoBoneFrame>()
		GZIPInputStream(Files.newInputStream(file)).bufferedReader(StandardCharsets.UTF_8).use { reader ->
			for (line in reader.lineSequence()) {
				if (line.isBlank()) continue
				val obj = Json.parseToJsonElement(line).jsonObject
				if (obj["type"]?.jsonPrimitive?.content != "frame") continue
				val floorLevel = obj.getValue("floorLevel").jsonPrimitive.float
				val skeletonHeight = obj.getValue("skeletonHeight").jsonPrimitive.float
				val bones = bodyPartMap<RecordedBone>()
				for ((name, element) in obj.getValue("bones").jsonObject.entries) {
					val bone = element.jsonObject
					val flags = bone.getValue("f").jsonArray
					bones[BodyPart.valueOf(name)] = RecordedBone(
						rotation = quaternion(bone.getValue("q").jsonArray),
						acceleration = vector(bone.getValue("a").jsonArray),
						position = bone["p"]?.jsonArray?.let(::vector),
						isRotationActive = flags[0].jsonPrimitive.int != 0,
						isAccelerationActive = flags[1].jsonPrimitive.int != 0,
						isPositionActive = flags[2].jsonPrimitive.int != 0,
					)
				}
				frames.add(AutoBoneFrame(floorLevel, skeletonHeight, bones))
			}
		}
		return frames
	}

	private fun frameJson(frame: AutoBoneFrame): JsonObject = buildJsonObject {
		put("type", "frame")
		put("floorLevel", frame.floorLevel)
		put("skeletonHeight", frame.skeletonHeight)
		put(
			"bones",
			buildJsonObject {
				for ((part, rec) in frame.bones) {
					put(
						part.name,
						buildJsonObject {
							put("q", quaternionJson(rec.rotation))
							put("a", vectorJson(rec.acceleration))
							rec.position?.let { put("p", vectorJson(it)) }
							put(
								"f",
								buildJsonArray {
									add(JsonPrimitive(if (rec.isRotationActive) 1 else 0))
									add(JsonPrimitive(if (rec.isAccelerationActive) 1 else 0))
									add(JsonPrimitive(if (rec.isPositionActive) 1 else 0))
								},
							)
						},
					)
				}
			},
		)
	}

	private fun vectorJson(v: Vector3): JsonArray = buildJsonArray {
		add(JsonPrimitive(v.x))
		add(JsonPrimitive(v.y))
		add(JsonPrimitive(v.z))
	}

	private fun quaternionJson(q: Quaternion): JsonArray = buildJsonArray {
		add(JsonPrimitive(q.w))
		add(JsonPrimitive(q.x))
		add(JsonPrimitive(q.y))
		add(JsonPrimitive(q.z))
	}

	private fun vector(array: JsonArray): Vector3 = Vector3(
		array[0].jsonPrimitive.float,
		array[1].jsonPrimitive.float,
		array[2].jsonPrimitive.float,
	)

	private fun quaternion(array: JsonArray): Quaternion = Quaternion(
		array[0].jsonPrimitive.float,
		array[1].jsonPrimitive.float,
		array[2].jsonPrimitive.float,
		array[3].jsonPrimitive.float,
	)
}
