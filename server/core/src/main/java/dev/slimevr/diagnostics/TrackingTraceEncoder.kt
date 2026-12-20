package dev.slimevr.diagnostics

import dev.slimevr.config.SettingsConfigState
import dev.slimevr.config.UserConfigData
import dev.slimevr.skeleton.ComputedSkeleton
import dev.slimevr.skeleton.IKTargets
import dev.slimevr.skeleton.InputSkeleton
import dev.slimevr.skeleton.SkeletonState
import dev.slimevr.tracker.TrackerState
import io.github.axisangles.ktmath.Quaternion
import io.github.axisangles.ktmath.Vector3
import kotlinx.serialization.json.JsonArray
import kotlinx.serialization.json.JsonNull
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.JsonPrimitive
import kotlinx.serialization.json.buildJsonArray
import kotlinx.serialization.json.buildJsonObject
import kotlinx.serialization.json.put
import solarxr_protocol.datatypes.BodyPart

private val TRACE_BODY_PARTS = listOf(
	BodyPart.HEAD,
	BodyPart.NECK,
	BodyPart.UPPER_CHEST,
	BodyPart.LOWER_CHEST,
	BodyPart.UPPER_WAIST,
	BodyPart.LOWER_WAIST,
	BodyPart.HIP,
	BodyPart.LEFT_SHOULDER,
	BodyPart.RIGHT_SHOULDER,
	BodyPart.LEFT_UPPER_ARM,
	BodyPart.RIGHT_UPPER_ARM,
	BodyPart.LEFT_LOWER_ARM,
	BodyPart.RIGHT_LOWER_ARM,
	BodyPart.LEFT_HAND,
	BodyPart.RIGHT_HAND,
	BodyPart.LEFT_UPPER_LEG,
	BodyPart.RIGHT_UPPER_LEG,
	BodyPart.LEFT_LOWER_LEG,
	BodyPart.RIGHT_LOWER_LEG,
	BodyPart.LEFT_FOOT,
	BodyPart.RIGHT_FOOT,
)

private fun vecJson(v: Vector3): JsonArray = buildJsonArray {
	add(JsonPrimitive(v.x))
	add(JsonPrimitive(v.y))
	add(JsonPrimitive(v.z))
}

private fun quatJson(q: Quaternion): JsonArray = buildJsonArray {
	add(JsonPrimitive(q.w))
	add(JsonPrimitive(q.x))
	add(JsonPrimitive(q.y))
	add(JsonPrimitive(q.z))
}

private fun putNullableString(builder: kotlinx.serialization.json.JsonObjectBuilder, key: String, value: String?) {
	if (value == null) {
		builder.put(key, JsonNull)
	} else {
		builder.put(key, value)
	}
}

object TrackingTraceEncoder {
	fun buildMetaJson(
		trackerStates: List<TrackerState>,
		settingsData: SettingsConfigState,
		userData: UserConfigData,
		nowMs: Long,
	): String = buildJsonObject {
		put("type", "meta")
		put("traceVersion", TrackingTrace.VERSION)
		put("t", nowMs)
		put("userHeight", userData.userHeight)
		put(
			"proportions",
			buildJsonObject {
				userData.proportions.forEach { (name, value) -> put(name, value) }
			},
		)
		val skeletonConfig = settingsData.skeletonConfig
		put(
			"skeletonToggles",
			buildJsonObject {
				put("floorClip", skeletonConfig.toggles.floorClip)
				put("skatingCorrection", skeletonConfig.toggles.skatingCorrection)
				put("toeSnap", skeletonConfig.toggles.toeSnap)
				put("footPlant", skeletonConfig.toggles.footPlant)
				put("mocapMode", skeletonConfig.toggles.mocapMode)
				put("useTrackerPositions", skeletonConfig.toggles.useTrackerPositions)
				put("enforceConstraints", skeletonConfig.toggles.enforceConstraints)
			},
		)
		put(
			"skeletonRatios",
			buildJsonObject {
				put("smoothingStrength", skeletonConfig.ratios.smoothingStrength)
				put("predictionStrength", skeletonConfig.ratios.predictionStrength)
				put("spineCurvature", skeletonConfig.ratios.spineCurvature)
				put("imputeSpineFromUpperToLower", skeletonConfig.ratios.imputeSpineFromUpperToLower)
				put("interpolateUpperLegsTwistWithLowerLegs", skeletonConfig.ratios.interpolateUpperLegsTwistWithLowerLegs)
				put("skatingCorrectionStrength", skeletonConfig.ratios.skatingCorrectionStrength)
			},
		)
		put("automaticRouting", settingsData.boneRoutingConfig.automatic)
		put(
			"trackers",
			buildJsonArray {
				trackerStates.sortedBy { it.id }.forEach { state ->
					add(
						buildJsonObject {
							put("id", state.id)
							put("hardwareId", state.hardwareId)
							put("name", state.name)
							putNullableString(this, "customName", state.customName)
							putNullableString(this, "bodyPart", state.bodyPart?.name)
							putNullableString(this, "intendedBodyPart", state.intendedBodyPart?.name)
							put("origin", state.origin.name)
							putNullableString(this, "driverName", state.driverName)
							put("status", state.status.name)
							putNullableString(this, "imuType", state.imuType?.name)
							put("mountingOrientation", quatJson(state.mountingOrientation))
							put("headingCorrection", quatJson(state.sessionCalibration.headingCorrection))
							put("attitudeAlignment", quatJson(state.sessionCalibration.attitudeAlignment))
							put("headingAlignment", quatJson(state.sessionCalibration.headingAlignment))
							put("rawRotation", quatJson(state.rawRotation))
							put("rotation", quatJson(state.rotation))
							state.rawPosition?.let { put("rawPosition", vecJson(it)) }
							state.position?.let { put("position", vecJson(it)) }
							put(
								"boneOffsets",
								buildJsonObject {
									state.boneOffsets.forEach { (part, offset) -> put(part.name, vecJson(offset)) }
								},
							)
						},
					)
				}
			},
		)
	}.toString()

	fun buildSampleJson(
		nowMs: Long,
		tick: Long,
		state: SkeletonState,
		rawInputs: InputSkeleton,
		processedInputs: InputSkeleton,
		computed: ComputedSkeleton,
		ikTargets: IKTargets,
	): String = buildJsonObject {
		put("type", "sample")
		put("t", nowMs)
		put("tick", tick)
		put("skeletonHeight", state.skeletonHeight)
		put("floorLevel", state.floorLevel)
		put("paused", state.paused)

		put(
			"raw",
			buildJsonObject {
				for ((part, bone) in rawInputs) {
					val anyActive = bone.isRotationActive || bone.isAccelerationActive || bone.isPositionActive
					if (!anyActive && part != BodyPart.HEAD) continue
					put(
						part.name,
						buildJsonObject {
							put("q", quatJson(bone.rotation))
							if (bone.isAccelerationActive) put("a", vecJson(bone.acceleration))
							if (bone.position != null) put("p", vecJson(bone.position!!))
							put(
								"f",
								buildJsonArray {
									add(JsonPrimitive(if (bone.isRotationActive) 1 else 0))
									add(JsonPrimitive(if (bone.isAccelerationActive) 1 else 0))
									add(JsonPrimitive(if (bone.isPositionActive) 1 else 0))
								},
							)
						},
					)
				}
			},
		)

		put(
			"processed",
			buildJsonObject {
				for (part in TRACE_BODY_PARTS) {
					val bone = processedInputs[part] ?: continue
					put(
						part.name,
						buildJsonObject {
							put("q", quatJson(bone.rotation))
							bone.position?.let { put("p", vecJson(it)) }
						},
					)
				}
			},
		)

		put(
			"bones",
			buildJsonObject {
				for (part in TRACE_BODY_PARTS) {
					val bone = computed[part] ?: continue
					put(
						part.name,
						buildJsonObject {
							put("h", vecJson(bone.headPosition))
							put("t", vecJson(bone.tailPosition))
							put("q", quatJson(bone.rotation))
						},
					)
				}
			},
		)

		put(
			"ikTargets",
			buildJsonObject {
				for ((part, target) in ikTargets) {
					put(part.name, vecJson(target))
				}
			},
		)
	}.toString()
}
