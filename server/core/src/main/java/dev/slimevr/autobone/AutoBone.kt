package dev.slimevr.autobone

import dev.slimevr.skeleton.BoneInput
import dev.slimevr.skeleton.ComputedSkeleton
import dev.slimevr.skeleton.InputSkeleton
import dev.slimevr.skeleton.bodyPartMap
import dev.slimevr.skeleton.buildBones
import dev.slimevr.skeleton.height
import dev.slimevr.skeleton.toBoneOffsets
import io.github.axisangles.ktmath.Vector3
import solarxr_protocol.datatypes.BodyPart
import solarxr_protocol.rpc.SkeletonBone
import kotlin.math.max
import kotlin.math.sqrt

/** Diagnostics of a fit, for logging and verification. */
data class AutoBoneDiagnostics(
	/** Bones whose rotation was actually measured in the recording (not imputed). */
	val measuredBones: Set<SkeletonBone>,
	/**
	 * Bones whose length actually appears in the measurements, so their fitted value came from the
	 * data and not solely from the anthropometric prior.
	 */
	val constrainedBones: Set<SkeletonBone>,
	/** Adjustable bones whose fitted length hit a bone limit and was clamped there. */
	val clampedBones: Set<SkeletonBone>,
	/** Posterior standard deviation of each adjustable bone length, in meters. */
	val posteriorStd: Map<SkeletonBone, Float>,
	/** Fitted length minus the anthropometric prior, in meters. */
	val priorDeviation: Map<SkeletonBone, Float>,
	/** Root mean square residual of the positional trackers, in meters. */
	val positionRmsError: Float,
	val framesTotal: Int,
	/** Distinct poses the fit was made from. */
	val framesUsed: Int,
	val footRows: Int,
	/** Horizontal equations of feet that stayed planted. */
	val stanceRows: Int,
	val positionRows: Int,
	/** Floor level found by the fit, in tracking space. */
	val floorLevel: Float,
	/** Distinct squatting or sitting poses with a planted foot. */
	val flexedPoses: Int,
	/** Fitted head drop per radian of hip flexion, in meters. */
	val backRounding: Float,
)

data class AutoBoneResult(
	/** Every bone length after the fit, in meters. */
	val lengths: Map<SkeletonBone, Float>,
	/** Fitted proportions to write into the user config, keyed by [SkeletonBone.name]. */
	val proportions: Map<String, Float>,
	/** Standing height (eye height) implied by the fitted lengths. */
	val height: Float,
	/** Root mean square foot-to-floor residual of the planted frames, in meters. */
	val footRmsError: Float,
	/** Extra information about how well each bone was determined. */
	val diagnostics: AutoBoneDiagnostics? = null,
)

/**
 * Fits body proportions to a recording of tracker poses by linear least squares.
 *
 * For fixed recorded rotations the forward kinematics of the skeleton is affine in the bone lengths,
 * so asking the ankles of planted feet to sit on the floor is a linear problem. The unknowns are the
 * bone lengths, the floor level, the rounding of the back and a small lean of each tracker: the floor
 * level the skeleton uses is derived from the current proportions and cannot be taken as a
 * measurement. A foot that stays planted must not slide either, which measures the thigh when
 * sitting down. What anchors the scale is the user height (the
 * sum of the [prior]'s height bones), and anthropometric priors decide whatever the recording cannot.
 *
 * Squatting or sitting is what tells thigh, shin and torso apart, so a recording without such poses
 * is refused rather than answered with the prior.
 */
object AutoBone {
	val ADJUSTABLE_BONES: List<SkeletonBone> = listOf(
		SkeletonBone.NECK,
		SkeletonBone.UPPER_CHEST,
		SkeletonBone.LOWER_CHEST,
		SkeletonBone.UPPER_WAIST,
		SkeletonBone.LOWER_WAIST,
		SkeletonBone.HIP,
		SkeletonBone.HIPS_WIDTH,
		SkeletonBone.UPPER_LEG,
		SkeletonBone.LOWER_LEG,
		SkeletonBone.SHOULDERS_DISTANCE,
		SkeletonBone.SHOULDERS_WIDTH,
		SkeletonBone.UPPER_ARM,
		SkeletonBone.LOWER_ARM,
	)

	/** The bones forming the head-to-ankle chain that determines the ankle positions. */
	internal val CHAIN_PARTS = arrayOf(
		BodyPart.HEAD,
		BodyPart.NECK,
		BodyPart.UPPER_CHEST,
		BodyPart.LOWER_CHEST,
		BodyPart.UPPER_WAIST,
		BodyPart.LOWER_WAIST,
		BodyPart.HIP,
		BodyPart.LEFT_UPPER_LEG,
		BodyPart.LEFT_LOWER_LEG,
		BodyPart.RIGHT_UPPER_LEG,
		BodyPart.RIGHT_LOWER_LEG,
	)

	/** The arm chain, evaluated so positional trackers (controllers) can constrain arm lengths. */
	private val ARM_PARTS = arrayOf(
		BodyPart.LEFT_SHOULDER,
		BodyPart.RIGHT_SHOULDER,
		BodyPart.LEFT_UPPER_ARM,
		BodyPart.RIGHT_UPPER_ARM,
		BodyPart.LEFT_LOWER_ARM,
		BodyPart.RIGHT_LOWER_ARM,
		BodyPart.LEFT_HAND,
		BodyPart.RIGHT_HAND,
	)

	private const val DEFAULT_EPOCHS = 12

	/** A fit worse than this RMS foot-floor error is rejected instead of being applied. */
	private const val MAX_FINAL_ERROR = 0.03f

	/**
	 * Minimum share of foot contacts that must agree with the fit. The error is only meaningful over
	 * the rows that survived, so without this a failed fit could drop every contradicting contact.
	 */
	private const val MIN_FOOT_INLIER_FRACTION = 0.5

	/** A thigh further than this from vertical counts as flexed (cos 35°). */
	private const val FLEXED_THIGH_VERTICALITY = 0.82f

	/** Distinct flexed poses needed to separate the thigh from the rest of the body. */
	private const val MIN_FLEXED_POSES = 3

	/** A bone is constrained when the measurements carry at least this multiple of its prior. */
	private const val CONSTRAINT_MIN_INFO_RATIO = 1.0

	/**
	 * Fits proportions to [frames].
	 *
	 * @param currentLengths every bone's current length, used as the base for non-adjustable bones.
	 * @param prior expected lengths for the user's height, keyed by bone
	 *   (see [dev.slimevr.skeleton.computeDefaultProportionsByBone]).
	 * @param onEpoch called after each iteration with the current estimate and RMS foot error.
	 * @throws IllegalArgumentException when the recording is empty or has no usable foot contact.
	 * @throws IllegalStateException when the recording cannot give trustworthy proportions, with the
	 *   reason as message.
	 */
	suspend fun process(
		frames: List<AutoBoneFrame>,
		currentLengths: Map<SkeletonBone, Float>,
		prior: Map<SkeletonBone, Float>,
		epochs: Int = DEFAULT_EPOCHS,
		onEpoch: suspend (epoch: Int, total: Int, error: Float, lengths: Map<SkeletonBone, Float>) -> Unit = { _, _, _, _ -> },
	): AutoBoneResult {
		require(frames.isNotEmpty()) { "Recording has no frames." }
		checkLegTrackers(frames)

		val measured = measuredBones(frames)
		val params = buildParams(prior, measured)
		val m = params.size
		val builder = RowBuilder(params, currentLengths, prior)
		val floorStart = medianFloorLevel(frames)

		val usable = usableFrames(frames)
		val legPoses = distinctLegPoses(usable)
		val armPoses = distinctArmPoses(usable)
		val rows = ArrayList<Row>(builder.priorRows(floorStart))
		var flexedPoses = 0
		for (frame in legPoses) {
			val before = rows.size
			builder.addFootRows(frame, rows)
			if (rows.size > before && isFlexed(frame)) flexedPoses++
		}
		for (stance in stances(frames, usable)) builder.addStanceRows(stance, rows)
		for (frame in armPoses) builder.addPositionRows(frame, rows)

		require(rows.any { it.kind == RowKind.FOOT }) { "Recording has no usable head position or planted foot contact." }
		check(flexedPoses >= MIN_FLEXED_POSES) {
			"Recording has no sitting pose with a flat foot, so leg lengths cannot be measured. " +
				"Sit down on a chair a few times during the recording."
		}

		var x = DoubleArray(builder.size) {
			if (it < m) {
				params[it].center
			} else if (it == m) {
				floorStart.toDouble()
			} else {
				0.0
			}
		}
		val robust = DoubleArray(rows.size) { 1.0 }
		val fixed = HashMap<Int, Double>()

		fun solve() {
			val (h, g) = normalEquations(rows, robust, builder.size, fixed)
			x = solveSymmetricPositiveDefinite(h, g)
			for ((k, value) in fixed) x[k] = value
		}

		suspend fun report(epoch: Int) = onEpoch(epoch, epochs, footError(rows, robust, x), lengthsFor(x, params, currentLengths))

		for (epoch in 1..epochs) {
			solve()
			for (i in rows.indices) robust[i] = robustWeight(rows[i], x)
			report(epoch)
		}

		// Clamp to the bone limits; when a clamp bites, fix that parameter and re-solve the rest
		while (true) {
			var clamped = false
			for (k in 0 until m) {
				if (k in fixed) continue
				val value = x[k].coerceIn(params[k].minValue, params[k].maxValue)
				if (value != x[k]) {
					fixed[k] = value
					clamped = true
				}
			}
			// A rounded back can only lower the head
			if (m + 1 !in fixed && x[m + 1] < 0.0) {
				fixed[m + 1] = 0.0
				clamped = true
			}
			if (!clamped) break
			solve()
		}
		if (fixed.isNotEmpty()) report(epochs)

		val footRows = rows.indices.filter { rows[it].kind == RowKind.FOOT }
		val inliers = footRows.count { robust[it] > 0.0 }
		check(inliers >= MIN_FOOT_INLIER_FRACTION * footRows.size) {
			"AutoBone fit failed: only $inliers of ${footRows.size} foot contacts agree with the fit."
		}
		val footError = footError(rows, robust, x)
		check(footError <= MAX_FINAL_ERROR) {
			"AutoBone fit failed: foot-floor error ${"%.2f".format(footError * 100f)} cm exceeds ${MAX_FINAL_ERROR * 100f} cm"
		}

		val lengths = lengthsFor(x, params, currentLengths)
		return AutoBoneResult(
			lengths = lengths,
			proportions = ADJUSTABLE_BONES.associate { it.name to lengths.getValue(it) },
			height = lengths.height(),
			footRmsError = footError,
			diagnostics = diagnostics(
				rows, robust, x, params, fixed, lengths, prior, measured,
				framesTotal = frames.size,
				framesUsed = (legPoses.toSet() + armPoses).size,
				flexedPoses = flexedPoses,
			),
		)
	}

	private fun isFlexed(frame: AutoBoneFrame): Boolean = FEET.any { (ankle, foot) ->
		val thigh = if (ankle == BodyPart.LEFT_LOWER_LEG) BodyPart.LEFT_UPPER_LEG else BodyPart.RIGHT_UPPER_LEG
		legMeasured(frame, ankle) &&
			footContactWeight(frame, ankle, foot) >= MIN_CONTACT_WEIGHT &&
			verticality(frame.bones.getValue(thigh)) < FLEXED_THIGH_VERTICALITY
	}

	/** Weighted RMS of the foot contacts, so uncertain (leaning) poses count for less. */
	private fun footError(rows: List<Row>, robust: DoubleArray, x: DoubleArray): Float {
		var sum = 0.0
		var weights = 0.0
		for (i in rows.indices) {
			if (rows[i].kind != RowKind.FOOT) continue
			val w = rows[i].weight * robust[i]
			val r = rows[i].residual(x)
			sum += w * r * r
			weights += w
		}
		return if (weights > 0.0) sqrt(sum / weights).toFloat() else 0f
	}

	private fun diagnostics(
		rows: List<Row>,
		robust: DoubleArray,
		x: DoubleArray,
		params: List<Param>,
		fixed: Map<Int, Double>,
		lengths: Map<SkeletonBone, Float>,
		prior: Map<SkeletonBone, Float>,
		measured: Set<SkeletonBone>,
		framesTotal: Int,
		framesUsed: Int,
		flexedPoses: Int,
	): AutoBoneDiagnostics {
		val (h, _) = normalEquations(rows, robust, x.size, fixed)
		val priorDeviation = HashMap<SkeletonBone, Float>()
		val posteriorStd = HashMap<SkeletonBone, Float>()
		val constrainedBones = HashSet<SkeletonBone>()
		val clampedBones = HashSet<SkeletonBone>()

		for (k in params.indices) {
			val param = params[k]
			// A clamped parameter is only held at a limit: report its prior uncertainty, not the
			// fake precision of the clamping constraint.
			val std = if (k in fixed) {
				clampedBones.addAll(param.bones)
				param.sigma
			} else {
				val unit = DoubleArray(x.size)
				unit[k] = 1.0
				sqrt(max(solveSymmetricPositiveDefinite(h, unit)[k], 0.0))
			}
			for (i in param.bones.indices) {
				val bone = param.bones[i]
				priorDeviation[bone] = lengths.getValue(bone) - prior.getValue(bone)
				posteriorStd[bone] = (std * param.weights[i]).toFloat()
			}

			var information = 0.0
			for (i in rows.indices) {
				if (rows[i].kind == RowKind.PRIOR) continue
				val c = rows[i].coefficients[k]
				information += rows[i].weight * robust[i] * c * c
			}
			if (information >= CONSTRAINT_MIN_INFO_RATIO / (param.sigma * param.sigma)) {
				constrainedBones.addAll(param.bones)
			}
		}

		var positionSum = 0.0
		var positionRows = 0
		var footRows = 0
		var stanceRows = 0
		for (i in rows.indices) {
			if (robust[i] <= 0.0) continue
			when (rows[i].kind) {
				RowKind.FOOT, RowKind.FOOT_DIFFERENCE -> footRows++

				RowKind.STANCE -> stanceRows++

				RowKind.POSITION -> {
					val r = rows[i].residual(x)
					positionSum += r * r
					positionRows++
				}

				RowKind.PRIOR -> {}
			}
		}

		return AutoBoneDiagnostics(
			measuredBones = measured,
			constrainedBones = constrainedBones,
			clampedBones = clampedBones,
			posteriorStd = posteriorStd,
			priorDeviation = priorDeviation,
			positionRmsError = if (positionRows > 0) sqrt(positionSum / positionRows).toFloat() else 0f,
			framesTotal = framesTotal,
			framesUsed = framesUsed,
			footRows = footRows,
			stanceRows = stanceRows,
			positionRows = positionRows,
			floorLevel = x[params.size].toFloat(),
			backRounding = x[params.size + 1].toFloat(),
			flexedPoses = flexedPoses,
		)
	}

	/** Runs FK on the head-to-ankle chain and the arm chain of [frame] with the given [lengths]. */
	internal fun chainSkeleton(frame: AutoBoneFrame, lengths: Map<SkeletonBone, Float>): ComputedSkeleton {
		val offsets = toBoneOffsets(lengths)
		val inputs: InputSkeleton = bodyPartMap()
		for (part in CHAIN_PARTS + ARM_PARTS) {
			val rec = frame.bones[part] ?: continue
			inputs[part] = BoneInput(
				bodyPart = part,
				headOffset = offsets.head[part] ?: Vector3.ZERO,
				offset = offsets.tail[part] ?: Vector3.ZERO,
				poseTime = null,
				rotation = rec.rotation,
				acceleration = rec.acceleration,
				position = rec.position,
				isRotationActive = true,
				isAccelerationActive = rec.isAccelerationActive,
				isPositionActive = rec.isPositionActive,
			)
		}
		val computed: ComputedSkeleton = bodyPartMap()
		buildBones(computed, inputs)
		return computed
	}
}
