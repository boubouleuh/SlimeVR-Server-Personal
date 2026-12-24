package dev.slimevr.autobone

import dev.slimevr.skeleton.BONE_SPECS
import dev.slimevr.skeleton.ComputedSkeleton
import dev.slimevr.skeleton.bodyPartMap
import dev.slimevr.skeleton.parentOf
import io.github.axisangles.ktmath.Quaternion
import io.github.axisangles.ktmath.Vector3
import solarxr_protocol.datatypes.BodyPart
import solarxr_protocol.rpc.SkeletonBone
import kotlin.math.acos
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin
import kotlin.math.sqrt

// The unknowns of the fit and the linear equations the recording gives about them.

/** The height-contributing bones, top to bottom. */
internal val HEIGHT_CHAIN = listOf(
	SkeletonBone.NECK,
	SkeletonBone.UPPER_CHEST,
	SkeletonBone.LOWER_CHEST,
	SkeletonBone.UPPER_WAIST,
	SkeletonBone.LOWER_WAIST,
	SkeletonBone.HIP,
	SkeletonBone.UPPER_LEG,
	SkeletonBone.LOWER_LEG,
)

private val TORSO_CHAIN = HEIGHT_CHAIN - setOf(SkeletonBone.UPPER_LEG, SkeletonBone.LOWER_LEG)

/** The body part whose rotation defines whether an adjustable bone's direction is measured. */
private val BONE_ROTATION_PARTS = mapOf(
	SkeletonBone.NECK to listOf(BodyPart.NECK),
	SkeletonBone.UPPER_CHEST to listOf(BodyPart.UPPER_CHEST),
	SkeletonBone.LOWER_CHEST to listOf(BodyPart.LOWER_CHEST),
	SkeletonBone.UPPER_WAIST to listOf(BodyPart.UPPER_WAIST),
	SkeletonBone.LOWER_WAIST to listOf(BodyPart.LOWER_WAIST),
	SkeletonBone.HIP to listOf(BodyPart.HIP),
	SkeletonBone.UPPER_LEG to listOf(BodyPart.LEFT_UPPER_LEG, BodyPart.RIGHT_UPPER_LEG),
	SkeletonBone.LOWER_LEG to listOf(BodyPart.LEFT_LOWER_LEG, BodyPart.RIGHT_LOWER_LEG),
	// The shoulders hang from the upper chest, their own trackers tell their direction
	SkeletonBone.SHOULDERS_DISTANCE to listOf(BodyPart.LEFT_SHOULDER, BodyPart.RIGHT_SHOULDER),
	SkeletonBone.SHOULDERS_WIDTH to listOf(BodyPart.UPPER_CHEST),
	SkeletonBone.UPPER_ARM to listOf(BodyPart.LEFT_UPPER_ARM, BodyPart.RIGHT_UPPER_ARM),
	SkeletonBone.LOWER_ARM to listOf(BodyPart.LEFT_LOWER_ARM, BodyPart.RIGHT_LOWER_ARM),
)

/** Standard deviation of a planted-ankle height, in meters. */
private const val FLOOR_SIGMA = 0.01

/**
 * Standard deviation of the height difference between two planted ankles, in meters. Much larger
 * than [FLOOR_SIGMA]: a few degrees of difference between the trackers of both thighs is worth
 * centimeters when sitting, and trusting it more pulls the thigh length far off.
 */
private const val FOOT_DIFFERENCE_SIGMA = 0.02

/** Standard deviation of a positional-tracker residual component, in meters. */
private const val POSITION_SIGMA = 0.02

/** Standard deviation of the user height (the HMD height calibration), in meters. */
private const val HEIGHT_SIGMA = 0.01

/** How far the real floor may be from the floor level the skeleton was using, in meters. */
private const val FLOOR_LEVEL_SIGMA = 0.1

/**
 * Prior standard deviation of a measured bone, as a fraction of its expected length. About the
 * spread of segment proportions between adults of the same height.
 */
private const val PRIOR_REL_SIGMA_MEASURED = 0.05

/** Prior standard deviation of a bone whose rotation is imputed, as a fraction of its length. */
private const val PRIOR_REL_SIGMA_UNMEASURED = 0.025

/** Prior standard deviation of a shared scale of an imputed torso group. */
private const val PRIOR_REL_SIGMA_GROUP = 0.05

/** Prior standard deviation of the hip width, only weakly constrained by pelvis roll. */
private const val PRIOR_REL_SIGMA_HIPS_WIDTH = 0.04

/** Smallest prior standard deviation, in meters, so tiny bones keep a usable weight. */
private const val MIN_PRIOR_SIGMA = 0.003

/**
 * How far the head may drop per radian of hip flexion because the back rounds, in meters. Fitted
 * from the data, with this as the prior standard deviation around zero.
 */
private const val ROUNDING_SIGMA = 0.02

/**
 * Standard deviation of how far a foot that stays planted seems to slide on the floor, in meters.
 * Includes what the straight torso and the yaw of the trackers get wrong, not only the foot itself.
 */
private const val STANCE_SIGMA = 0.03

/** Fewest distinct poses in a stance for its horizontal position to tell something. */
private const val MIN_STANCE_POSES = 3

/**
 * How far a tracker may lean forward or back from its bone, in radians. The reset takes the pose of
 * the user as perfectly straight, and straps shift on the body, so a few degrees are normal.
 */
private const val TRACKER_PITCH_SIGMA = 4.0 * Math.PI / 180.0

/** Perturbation used to measure the effect of a tracker pitch error, in radians. */
private const val PITCH_STEP = 0.01

/** The bones that share a tracker pitch error. Untracked torso bones follow the tracked ones. */
private val PITCH_GROUPS = listOf(
	listOf(BodyPart.NECK, BodyPart.UPPER_CHEST, BodyPart.LOWER_CHEST),
	listOf(BodyPart.UPPER_WAIST, BodyPart.LOWER_WAIST, BodyPart.HIP),
	listOf(BodyPart.LEFT_UPPER_LEG),
	listOf(BodyPart.RIGHT_UPPER_LEG),
	listOf(BodyPart.LEFT_LOWER_LEG),
	listOf(BodyPart.RIGHT_LOWER_LEG),
)

/** Perturbation used to measure the affine coefficients of the forward model. */
private const val LINEAR_STEP = 1.0

/**
 * A solved bone parameter: a bone length, or a shared scale factor for a group of tied bones.
 * Bone lengths are `weights[i] * value` (weights are 1 for a single bone, the prior lengths for a
 * group). The floor level, the back rounding and the tracker pitch errors are extra unknowns placed after
 * the last parameter.
 */
internal class Param(
	val bones: List<SkeletonBone>,
	val weights: DoubleArray,
	val center: Double,
	val sigma: Double,
	val minValue: Double,
	val maxValue: Double,
)

/** Adjustable bones whose rotation is measured in at least half of the recorded frames. */
internal fun measuredBones(frames: List<AutoBoneFrame>): Set<SkeletonBone> = AutoBone.ADJUSTABLE_BONES.filterTo(HashSet()) { bone ->
	// Hip width has no direction of its own, it is never "measured"
	val parts = BONE_ROTATION_PARTS[bone] ?: emptyList()
	frames.count { frame -> parts.any { frame.bones[it]?.isRotationActive == true } } * 2 >= frames.size
}

/**
 * The unknowns of the fit: consecutive unmeasured torso bones share one scale on the prior (their
 * shape is kept, only their total length can move).
 */
internal fun buildParams(prior: Map<SkeletonBone, Float>, measured: Set<SkeletonBone>): List<Param> {
	val params = ArrayList<Param>()
	var i = 0
	while (i < HEIGHT_CHAIN.size) {
		if (HEIGHT_CHAIN[i] in measured) {
			params.add(singleParam(HEIGHT_CHAIN[i], prior, PRIOR_REL_SIGMA_MEASURED))
			i++
			continue
		}
		var j = i
		while (j < HEIGHT_CHAIN.size && HEIGHT_CHAIN[j] !in measured) j++
		val run = HEIGHT_CHAIN.subList(i, j)
		params.add(if (run.size == 1) singleParam(run[0], prior, PRIOR_REL_SIGMA_UNMEASURED) else groupParam(run, prior))
		i = j
	}
	for (bone in AutoBone.ADJUSTABLE_BONES) {
		if (bone in HEIGHT_CHAIN) continue
		val relSigma = when {
			bone == SkeletonBone.HIPS_WIDTH -> PRIOR_REL_SIGMA_HIPS_WIDTH
			bone in measured -> PRIOR_REL_SIGMA_MEASURED
			else -> PRIOR_REL_SIGMA_UNMEASURED
		}
		params.add(singleParam(bone, prior, relSigma))
	}
	return params
}

private fun singleParam(bone: SkeletonBone, prior: Map<SkeletonBone, Float>, relSigma: Double): Param {
	val expected = prior.getValue(bone).toDouble()
	val spec = BONE_SPECS.getValue(bone)
	return Param(
		bones = listOf(bone),
		weights = doubleArrayOf(1.0),
		center = expected,
		sigma = max(relSigma * expected, MIN_PRIOR_SIGMA),
		minValue = spec.min.toDouble(),
		maxValue = spec.max.toDouble(),
	)
}

private fun groupParam(bones: List<SkeletonBone>, prior: Map<SkeletonBone, Float>): Param {
	val weights = DoubleArray(bones.size) { prior.getValue(bones[it]).toDouble() }
	var minValue = Double.NEGATIVE_INFINITY
	var maxValue = Double.POSITIVE_INFINITY
	for ((k, bone) in bones.withIndex()) {
		val spec = BONE_SPECS.getValue(bone)
		minValue = max(minValue, spec.min / weights[k])
		maxValue = min(maxValue, spec.max / weights[k])
	}
	return Param(bones, weights, center = 1.0, sigma = PRIOR_REL_SIGMA_GROUP, minValue, maxValue)
}

internal fun lengthsFor(p: DoubleArray, params: List<Param>, base: Map<SkeletonBone, Float>): Map<SkeletonBone, Float> {
	val result = HashMap(base)
	for (k in params.indices) {
		val param = params[k]
		for (i in param.bones.indices) {
			result[param.bones[i]] = (p[k] * param.weights[i]).toFloat()
		}
	}
	return result
}

/**
 * Hip flexion of the measured legs, in radians. The back rounds when the hips flex, and no tracker
 * sees it: the head ends up lower than a straight torso would put it.
 */
private fun hipFlexion(frame: AutoBoneFrame): Double {
	val down = Vector3(0f, -1f, 0f)
	val hip = frame.bones[BodyPart.HIP]?.rotation?.sandwich(down) ?: return 0.0
	val angles = FEET.mapNotNull { (ankle, _) ->
		if (!legMeasured(frame, ankle)) return@mapNotNull null
		val thighPart = if (ankle == BodyPart.LEFT_LOWER_LEG) BodyPart.LEFT_UPPER_LEG else BodyPart.RIGHT_UPPER_LEG
		val thigh = frame.bones.getValue(thighPart).rotation.sandwich(down)
		acos((hip.x * thigh.x + hip.y * thigh.y + hip.z * thigh.z).coerceIn(-1f, 1f)).toDouble()
	}
	return if (angles.isEmpty()) 0.0 else angles.average()
}

/** Turns frames into linear equations over the unknowns. */
internal class RowBuilder(
	private val params: List<Param>,
	private val baseLengths: Map<SkeletonBone, Float>,
	private val prior: Map<SkeletonBone, Float>,
) {
	private val m = params.size
	private val start = DoubleArray(m) { params[it].center }

	private val torsoParams = params.indices.filter { params[it].bones.first() in TORSO_CHAIN }

	/** Index of the first tracker pitch error. */
	private val firstPitch = m + 2

	/** Number of unknowns: bone parameters, floor level, back rounding and tracker pitch errors. */
	val size = firstPitch + PITCH_GROUPS.size

	/** Gaussian priors on every unknown, and the total height tied to the user height. */
	fun priorRows(floorLevel: Float): List<Row> {
		val rows = ArrayList<Row>(size + 1)
		for (k in 0 until m) {
			val c = DoubleArray(size)
			c[k] = 1.0
			rows.add(Row(c, params[k].center, params[k].sigma, 1.0, RowKind.PRIOR))
		}
		val floor = DoubleArray(size)
		floor[m] = 1.0
		rows.add(Row(floor, floorLevel.toDouble(), FLOOR_LEVEL_SIGMA, 1.0, RowKind.PRIOR))

		val rounding = DoubleArray(size)
		rounding[m + 1] = 1.0
		rows.add(Row(rounding, 0.0, ROUNDING_SIGMA, 1.0, RowKind.PRIOR))

		for (k in firstPitch until size) {
			val pitch = DoubleArray(size)
			pitch[k] = 1.0
			rows.add(Row(pitch, 0.0, TRACKER_PITCH_SIGMA, 1.0, RowKind.PRIOR))
		}

		val height = DoubleArray(size)
		for (k in 0 until m) {
			val param = params[k]
			for (i in param.bones.indices) {
				if (param.bones[i] in HEIGHT_CHAIN) height[k] += param.weights[i]
			}
		}
		val userHeight = HEIGHT_CHAIN.sumOf { prior.getValue(it).toDouble() }
		rows.add(Row(height, userHeight, HEIGHT_SIGMA, 1.0, RowKind.PRIOR))
		return rows
	}

	/**
	 * Planted feet against the floor, and the height difference between both ankles when both are
	 * planted, which does not depend on the torso nor on the floor and tells the hip width.
	 */
	fun addFootRows(frame: AutoBoneFrame, rows: MutableList<Row>) {
		val torso = effectiveTorso(frame, prior)
		if (!torso.usable) return
		val model = linearize(torso.frame) ?: return
		val heightNoise = torso.heightNoise.toDouble()
		val sigma = sqrt(FLOOR_SIGMA * FLOOR_SIGMA + heightNoise * heightNoise)

		val planted = ArrayList<Row>(2)
		for ((ankle, foot) in FEET) {
			if (!legMeasured(frame, ankle)) continue
			val quality = footContactWeight(frame, ankle, foot)
			if (quality < MIN_CONTACT_WEIGHT) continue
			// ankleY(p) - floor + rounding * flexion = 0
			val row = model.row(ankle, component = 1, tail = true, measured = 0f, sigma, quality, RowKind.FOOT) ?: continue
			row.coefficients[m] = -1.0
			row.coefficients[m + 1] = hipFlexion(torso.frame)
			planted.add(row)
		}
		rows.addAll(planted)

		if (planted.size == 2) {
			val (left, right) = planted
			rows.add(
				Row(
					DoubleArray(size) { left.coefficients[it] - right.coefficients[it] },
					left.target - right.target,
					FOOT_DIFFERENCE_SIGMA,
					min(left.quality, right.quality),
					RowKind.FOOT_DIFFERENCE,
				),
			)
		}
	}

	/**
	 * A foot that stays planted does not move horizontally either. While sitting down the hips go back
	 * by about a thigh length, so this measures the thigh without relying on the floor level nor on
	 * the prior. Where the foot is planted is unknown, so positions are relative to the stance's mean.
	 *
	 * The torso lengths are not adjusted from this: a leaning back curves, which moves the head much
	 * more horizontally than vertically, and the torso would absorb that error.
	 */
	fun addStanceRows(stance: Stance, rows: MutableList<Row>) {
		val models = stance.frames.mapNotNull { frame ->
			effectiveTorso(frame, prior).takeIf { it.usable }?.let { linearize(it.frame) }
		}
		if (models.size < MIN_STANCE_POSES) return
		for (component in intArrayOf(0, 2)) {
			val positions = models.mapNotNull {
				it.row(stance.ankle, component, tail = true, measured = 0f, STANCE_SIGMA, quality = 1.0, RowKind.STANCE)
			}
			if (positions.size < MIN_STANCE_POSES) continue
			val mean = DoubleArray(size) { k -> positions.sumOf { it.coefficients[k] } / positions.size }
			val meanTarget = positions.sumOf { it.target } / positions.size
			for (row in positions) {
				val relative = DoubleArray(size) { row.coefficients[it] - mean[it] }
				var target = row.target - meanTarget
				for (k in torsoParams) {
					target -= relative[k] * start[k]
					relative[k] = 0.0
				}
				rows.add(Row(relative, target, row.sigma, row.quality, RowKind.STANCE))
			}
		}
	}

	/** Predicted bone position against the measured one, for positional trackers (controllers). */
	fun addPositionRows(frame: AutoBoneFrame, rows: MutableList<Row>) {
		var model: LinearFrame? = null
		for ((part, rec) in frame.bones) {
			if (part == BodyPart.HEAD || !rec.isPositionActive) continue
			val measured = rec.position ?: continue
			if (!positionChainMeasured(frame, part)) continue
			val linear = model ?: linearize(effectiveTorso(frame, prior).frame)?.also { model = it } ?: return
			for (component in 0 until 3) {
				val value = measured.component(component)
				linear.row(part, component, tail = false, value, POSITION_SIGMA, 1.0, RowKind.POSITION)?.let { rows.add(it) }
			}
		}
	}

	/** The forward model of one frame: bone positions are affine in the unknowns. */
	private inner class LinearFrame(
		private val base: ComputedSkeleton,
		private val perturbed: Array<ComputedSkeleton>,
		private val pitched: List<ComputedSkeleton>,
	) {
		/** Equation "predicted [component] of [part] = [measured]", or null if [part] is absent. */
		fun row(
			part: BodyPart,
			component: Int,
			tail: Boolean,
			measured: Float,
			sigma: Double,
			quality: Double,
			kind: RowKind,
		): Row? {
			fun ComputedSkeleton.value(): Double? {
				val bone = this[part] ?: return null
				val position = if (tail) bone.tailPosition else bone.headPosition
				return position.component(component).toDouble()
			}
			val baseValue = base.value() ?: return null
			val coefficients = DoubleArray(size)
			var target = measured - baseValue
			for (k in 0 until m) {
				coefficients[k] = ((perturbed[k].value() ?: return null) - baseValue) / LINEAR_STEP
				target += coefficients[k] * start[k]
			}
			for (k in pitched.indices) {
				coefficients[firstPitch + k] = ((pitched[k].value() ?: return null) - baseValue) / PITCH_STEP
			}
			return Row(coefficients, target, sigma, quality, kind)
		}
	}

	private fun linearize(frame: AutoBoneFrame): LinearFrame? {
		if (frame.bones[BodyPart.HEAD]?.position == null) return null
		fun evaluate(p: DoubleArray) = AutoBone.chainSkeleton(frame, lengthsFor(p, params, baseLengths))
		val perturbed = Array(m) { k ->
			val p = start.copyOf()
			p[k] += LINEAR_STEP
			evaluate(p)
		}
		val startLengths = lengthsFor(start, params, baseLengths)
		val pitched = PITCH_GROUPS.map { AutoBone.chainSkeleton(effectiveTorso(pitch(frame, it), prior).frame, startLengths) }
		return LinearFrame(evaluate(start), perturbed, pitched)
	}
}

/** [frame] with the trackers of [parts] leaning by [PITCH_STEP] more. */
private fun pitch(frame: AutoBoneFrame, parts: List<BodyPart>): AutoBoneFrame {
	val lean = Quaternion(cos(PITCH_STEP / 2).toFloat(), sin(PITCH_STEP / 2).toFloat(), 0f, 0f)
	val bones = bodyPartMap<RecordedBone>()
	for ((part, rec) in frame.bones) bones[part] = if (part in parts) rec.copy(rotation = rec.rotation * lean) else rec
	return AutoBoneFrame(frame.floorLevel, frame.skeletonHeight, bones)
}

/**
 * Whether the predicted head position of [part] only depends on measured rotations. NECK counts as
 * measured when UPPER_CHEST is, because an untracked neck follows the chest.
 */
private fun positionChainMeasured(frame: AutoBoneFrame, part: BodyPart): Boolean {
	var current = parentOf(part)
	while (current != null && current != BodyPart.HEAD) {
		val active = frame.bones[current]?.isRotationActive == true
		val trusted = active || (current == BodyPart.NECK && frame.bones[BodyPart.UPPER_CHEST]?.isRotationActive == true)
		if (!trusted) return false
		current = parentOf(current)
	}
	return true
}

private fun Vector3.component(component: Int): Float = when (component) {
	0 -> x
	1 -> y
	else -> z
}
