package dev.slimevr.autobone

import dev.slimevr.skeleton.BONE_SPECS
import dev.slimevr.skeleton.BoneInput
import dev.slimevr.skeleton.ComputedSkeleton
import dev.slimevr.skeleton.InputSkeleton
import dev.slimevr.skeleton.bodyPartMap
import dev.slimevr.skeleton.buildBones
import dev.slimevr.skeleton.height
import dev.slimevr.skeleton.parentOf
import dev.slimevr.skeleton.toBoneOffsets
import io.github.axisangles.ktmath.Vector3
import solarxr_protocol.datatypes.BodyPart
import solarxr_protocol.rpc.SkeletonBone
import kotlin.math.abs
import kotlin.math.asin
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sqrt

/** Diagnostics of a fit, for logging and verification. */
data class AutoBoneDiagnostics(
	/** Bones whose rotation was actually measured in the recording (not imputed). */
	val measuredBones: Set<SkeletonBone>,
	/**
	 * Bones whose length actually appears in at least one measurement row, so their fitted value
	 * came from the data and not solely from the anthropometric prior.
	 */
	val constrainedBones: Set<SkeletonBone>,
	/** Adjustable bones whose fitted length hit a bone limit and was clamped there. */
	val clampedBones: Set<SkeletonBone>,
	/**
	 * Posterior standard deviation of each adjustable bone length, in meters. For clamped bones,
	 * which are only held at a limit, this is the prior sigma rather than a precision from the
	 * clamping constraint.
	 */
	val posteriorStd: Map<SkeletonBone, Float>,
	/** Fitted length minus the anthropometric prior, in meters. */
	val priorDeviation: Map<SkeletonBone, Float>,
	/** Root mean square residual of the positional trackers, in meters. */
	val positionRmsError: Float,
	val framesTotal: Int,
	/** Frames actually selected for the fit after floor filtering and pose subsampling. */
	val framesUsed: Int,
	val footRows: Int,
	val positionRows: Int,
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
 * For fixed recorded rotations the forward kinematics of the skeleton is affine in the bone lengths:
 * every bone position is a linear combination of the (adjustable) lengths. The predicted ankle
 * heights are therefore linear in the lengths, so fitting the skeleton to the floor while staying
 * near anthropometric priors is a regularized linear least squares problem, solved directly.
 *
 * A foot is treated as planted when its recorded acceleration is low and its sole is flat; planted
 * ankles must touch the floor (`ankleY(x) - floor`). Bones with a measured position add
 * `position(x) - measured` rows, which also let the arm lengths be fitted from controllers.
 *
 * Only bones whose rotation is measured are fitted individually. Consecutive unmeasured bones of
 * the torso share one scale factor on the anthropometric prior (their shape is kept, only their
 * total length can move). When an unmeasured torso bends, the imputed waist rotations are
 * uncertain, so the foot rows of that frame get a variance inflated by the torso height
 * uncertainty instead of the frame being discarded; this keeps seated and squatting frames, which
 * are the ones that identify the thigh/shin split, while transition frames with a very bent torso
 * naturally end up with almost no weight. The prior has a standard deviation proportional to
 * the expected length, so it is negligible where the recording is informative and decides the
 * directions the recording cannot determine.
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

	/** The height-contributing bones, top to bottom. */
	private val CHAIN_BONE_ORDER = listOf(
		SkeletonBone.NECK,
		SkeletonBone.UPPER_CHEST,
		SkeletonBone.LOWER_CHEST,
		SkeletonBone.UPPER_WAIST,
		SkeletonBone.LOWER_WAIST,
		SkeletonBone.HIP,
		SkeletonBone.UPPER_LEG,
		SkeletonBone.LOWER_LEG,
	)

	/** The torso bones the spine processor interpolates, top to bottom. */
	private val SPINE_CHAIN = listOf(
		BodyPart.UPPER_CHEST,
		BodyPart.LOWER_CHEST,
		BodyPart.UPPER_WAIST,
		BodyPart.LOWER_WAIST,
		BodyPart.HIP,
	)

	private val SPINE_BONE = mapOf(
		BodyPart.UPPER_CHEST to SkeletonBone.UPPER_CHEST,
		BodyPart.LOWER_CHEST to SkeletonBone.LOWER_CHEST,
		BodyPart.UPPER_WAIST to SkeletonBone.UPPER_WAIST,
		BodyPart.LOWER_WAIST to SkeletonBone.LOWER_WAIST,
		BodyPart.HIP to SkeletonBone.HIP,
	)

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
		SkeletonBone.SHOULDERS_DISTANCE to listOf(BodyPart.LEFT_SHOULDER, BodyPart.RIGHT_SHOULDER),
		SkeletonBone.SHOULDERS_WIDTH to listOf(BodyPart.NECK),
		SkeletonBone.UPPER_ARM to listOf(BodyPart.LEFT_UPPER_ARM, BodyPart.RIGHT_UPPER_ARM),
		SkeletonBone.LOWER_ARM to listOf(BodyPart.LEFT_LOWER_ARM, BodyPart.RIGHT_LOWER_ARM),
	)

	/** Ankle body part to the foot tracker whose acceleration tells whether it is planted. */
	private val FEET = arrayOf(
		BodyPart.LEFT_LOWER_LEG to BodyPart.LEFT_FOOT,
		BodyPart.RIGHT_LOWER_LEG to BodyPart.RIGHT_FOOT,
	)

	/** Acceleration (m/s²) at which a foot's planted weight drops to one half. */
	private const val PLANTED_ACCELERATION = 0.5f

	/** Row weights below this are ignored. */
	private const val MIN_CONTACT_WEIGHT = 0.05

	/** Standard deviation of a planted-ankle residual, in meters. */
	private const val FLOOR_SIGMA = 0.01

	/** Standard deviation of a positional-tracker residual component, in meters. */
	private const val POSITION_SIGMA = 0.02

	/** Prior standard deviation of a measured bone, as a fraction of its expected length. */
	private const val PRIOR_REL_SIGMA_MEASURED = 0.08

	/** Prior standard deviation of a bone whose rotation is imputed, as a fraction of its length. */
	private const val PRIOR_REL_SIGMA_UNMEASURED = 0.025

	/** Prior standard deviation of a shared scale of an imputed torso group. */
	private const val PRIOR_REL_SIGMA_GROUP = 0.05

	/** Prior standard deviation of the hip width, only weakly constrained by pelvis roll. */
	private const val PRIOR_REL_SIGMA_HIPS_WIDTH = 0.04

	/** Smallest prior standard deviation, in meters, so tiny bones keep a usable weight. */
	private const val MIN_PRIOR_SIGMA = 0.003

	/**
	 * Fraction of the worst-case vertical span change of an imputed torso run that is taken as its
	 * height uncertainty, added to the variance of the foot rows of a bent torso.
	 */
	private const val IMPUTED_TORSO_UNCERTAINTY_FRACTION = 1.0f

	/**
	 * Largest bend between the measured torso bones above and below an imputed torso run that the
	 * foot rows tolerate. Seated/squatting poses bend the pelvis relative to the chest by ~25° and
	 * are kept; deeper bends (bending over, twisting with reach) make the reconstructed torso height
	 * too unreliable and their foot rows are ignored.
	 */
	private const val MAX_IMPUTED_TORSO_BEND = 30.0 * Math.PI / 180.0

	/**
	 * Above this torso bend an imputed-torso frame is only "tentative", and only when its knees
	 * are bent enough to tell the thigh and shin lengths apart. Its foot rows are kept only when
	 * they agree with the fit from the unbent frames, so a bent pose with straight legs (which
	 * only biases the torso) or a seated recording whose leg orientation is off cannot drag the
	 * proportions around.
	 */
	private const val TENTATIVE_TORSO_BEND = 6.0 * Math.PI / 180.0

	/** Minimum knee bend for a bent-torso frame to be used for the thigh/shin split. */
	private const val BENT_LEG_KNEE_ANGLE = 25.0 * Math.PI / 180.0

	/** Foot tilt below which the ankle is trusted to sit at floor level. */
	private const val FOOT_FLAT_TOLERANCE = 10f * (Math.PI.toFloat() / 180f)

	/** Frames whose floor level differs more than this from the recording median are ignored. */
	private const val FLOOR_LEVEL_TOLERANCE = 0.01f

	/** Huber threshold for the measurement residuals, in meters. */
	private const val HUBER_DELTA = 0.02

	/**
	 * Measurement rows whose residual exceeds this are treated as inconsistent contacts (e.g. a
	 * foot thought planted that is not really on the floor, or a badly calibrated limb orientation
	 * during a bent pose) and dropped from the fit instead of only being Huber-weighted.
	 */
	private const val REJECT_DELTA = 0.05

	/** A fit worse than this RMS foot-floor error is rejected instead of being applied. */
	private const val MAX_FINAL_ERROR = 0.03f

	/**
	 * Minimum share of admissible absolute foot-contact rows that must remain inliers after
	 * outlier rejection. The RMS error is only meaningful over the rows that survived, so without
	 * this check a failed fit could reject every contradicting row and report an error of zero.
	 * Half is the breakdown point of the robust fit: past it the majority of contacts disagree
	 * with the model and the fit cannot be trusted. Ankle-difference rows do not count: they stay
	 * near zero when both feet are uniformly off the floor and cannot vouch for floor contact.
	 * Tentative rows discarded by the bent-torso screening are not admissible and neither count as
	 * inliers nor lower the required share.
	 */
	private const val MIN_FOOT_INLIER_FRACTION = 0.5

	/** Perturbation used to measure the affine coefficients of the forward model. */
	private const val LINEAR_STEP = 1.0

	private const val DEFAULT_EPOCHS = 12

	private const val FIXED_WEIGHT = 1e12

	/**
	 * A parameter is reported as constrained only when the measurement rows carry at least this
	 * multiple of its prior precision (1 / sigma²). A tiny nonzero row information (e.g. from
	 * sensor noise tilting an otherwise unobservable bone) leaves the posterior essentially at the
	 * prior, so it must not count as determined by the data.
	 */
	private const val CONSTRAINT_MIN_INFO_RATIO = 1.0

	private enum class RowKind { FOOT, FOOT_DIFFERENCE, POSITION }

	private fun RowKind.isFoot(): Boolean = this == RowKind.FOOT || this == RowKind.FOOT_DIFFERENCE

	/** One planted foot of a frame: affine ankle Y coefficients, floor intercept and quality. */
	private class FootObservation(
		val coefficients: DoubleArray,
		/** floor - baseY: the affine ankle height minus the floor, before the length terms. */
		val interior: Double,
		/** Planted and flat quality, in [0, 1]. */
		val quality: Double,
	)

	private data class ResidualRow(
		val coefficients: DoubleArray,
		val target: Double,
		/** Precision of the row (1 / variance), including the planted/foot-flat/torso quality. */
		val weight: Double,
		/** Whether the row is Huber-reweighted during IRLS. */
		val robust: Boolean,
		val kind: RowKind,
		/**
		 * Row from a frame whose unmeasured torso is bent enough that the reconstructed spine may
		 * be off. It is only kept if it agrees with the fit made from the reliable frames.
		 */
		val tentative: Boolean = false,
	)

	/**
	 * A solved parameter: a bone length, or a shared scale factor for a group of tied bones.
	 * Bone lengths are `weights[i] * value` (weights are 1 for a single bone, the prior lengths for
	 * a group).
	 */
	private class Param(
		val bones: List<SkeletonBone>,
		val weights: DoubleArray,
		val center: Double,
		val sigma: Double,
		val minValue: Double,
		val maxValue: Double,
	)

	/**
	 * Fits proportions to [frames].
	 *
	 * @param currentLengths every bone's current length, used as the base for non-adjustable bones.
	 * @param prior expected lengths (e.g. [dev.slimevr.skeleton.computeDefaultProportionsByBone])
	 *   for the adjustable bones, keyed by bone.
	 * @param onEpoch called after each iteration with the current estimate and RMS foot error.
	 */
	suspend fun process(
		frames: List<AutoBoneFrame>,
		currentLengths: Map<SkeletonBone, Float>,
		prior: Map<SkeletonBone, Float>,
		epochs: Int = DEFAULT_EPOCHS,
		onEpoch: suspend (epoch: Int, total: Int, error: Float, lengths: Map<SkeletonBone, Float>) -> Unit = { _, _, _, _ -> },
	): AutoBoneResult {
		require(frames.isNotEmpty()) { "Recording has no frames." }

		val measured = measuredBones(frames)
		val params = buildParams(prior, measured)
		val m = params.size
		val p0 = DoubleArray(m) { params[it].center }

		// Ignore frames whose floor level disagrees with the recording (e.g. a reset mid-recording).
		val sortedFloors = frames.map { it.floorLevel }.sorted()
		val medianFloor = sortedFloors[sortedFloors.size / 2]
		val usableFrames = frames.filter { frame ->
			if (abs(frame.floorLevel - medianFloor) > FLOOR_LEVEL_TOLERANCE) {
				false
			} else {
				val head = frame.bones[BodyPart.HEAD]
				head != null && head.isPositionActive && head.position != null
			}
		}

		// Consecutive frames are strongly correlated: group frames into poses that barely moved
		// and keep one representative per pose, so a held pose does not count as many independent
		// rows. Pick the representative with the best foot-contact quality so a foot that is still
		// moving when the pose stabilizes does not discard the settled frames that follow.
		val selectedFrames = ArrayList<AutoBoneFrame>()
		var clusterStart: AutoBoneFrame? = null
		var bestFrame: AutoBoneFrame? = null
		var bestQuality = Double.NEGATIVE_INFINITY
		for (frame in usableFrames) {
			if (clusterStart == null || poseChanged(clusterStart, frame)) {
				bestFrame?.let { selectedFrames.add(it) }
				clusterStart = frame
				bestFrame = frame
				bestQuality = footContactQuality(frame)
			} else {
				val quality = footContactQuality(frame)
				if (quality > bestQuality) {
					bestFrame = frame
					bestQuality = quality
				}
			}
		}
		bestFrame?.let { selectedFrames.add(it) }

		// The forward model is affine in the lengths, so its coefficients are built once.
		val rows = ArrayList<ResidualRow>()
		for (frame in selectedFrames) {
			val effective = effectiveFrame(frame, prior)
			addFrameRows(frame, effective, params, currentLengths, p0, rows)
		}
		require(rows.any { it.kind.isFoot() }) {
			"Recording has no usable head position or planted foot contact."
		}

		var p = p0.copyOf()
		val robustWeights = DoubleArray(rows.size) { 1.0 }
		val rejected = BooleanArray(rows.size)

		// Rows from bent imputed torsos are only kept if they agree with the fit obtained from the
		// reliable (unbent) frames. This lets a well-calibrated sitting/squat recording contribute
		// while a bent pose whose orientation or contact is off (calibration error, feet not really
		// on the floor) cannot drag the whole fit away from the upright frames.
		val hasReliableFoot = rows.any { it.kind.isFoot() && !it.tentative }
		if (hasReliableFoot && rows.any { it.tentative }) {
			val reliableAllowed = BooleanArray(rows.size) { i -> !rows[i].tentative }
			// The reliable rows can still contain inconsistent contacts; screen the tentative
			// rows against a robust fit so those contacts cannot shift the reference fit and
			// wrongly reject valid tentative frames.
			val reliableFit = robustFit(rows, reliableAllowed, params, DEFAULT_EPOCHS)
			var tentativeFootRows = 0
			var rejectedFootRows = 0
			for (i in rows.indices) {
				if (!rows[i].tentative) continue
				val r = abs(dot(rows[i].coefficients, reliableFit) - rows[i].target)
				if (r > HUBER_DELTA) {
					rejected[i] = true
					robustWeights[i] = 0.0
					if (rows[i].kind.isFoot()) rejectedFootRows++
				}
				if (rows[i].kind.isFoot()) tentativeFootRows++
			}
			// If a large share of the bent-knee frames disagree with the upright ones, the bent
			// poses as a whole are unreliable (orientation calibration off, feet not really flat on
			// the floor); keep none of them rather than fitting the self-consistent minority.
			if (tentativeFootRows > 0 && rejectedFootRows * 4 > tentativeFootRows) {
				for (i in rows.indices) {
					if (rows[i].tentative) {
						rejected[i] = true
						robustWeights[i] = 0.0
					}
				}
			}
		}

		var footError = Float.MAX_VALUE

		for (epoch in 0 until epochs) {
			p = solve(rows, robustWeights, params, BooleanArray(m), DoubleArray(m))

			// Huber reweighting of every measurement row, plus rejection of rows far beyond the
			// expected floor noise so a few inconsistent contacts cannot dominate the fit.
			var footSumSq = 0.0
			var footCount = 0
			for (i in rows.indices) {
				val row = rows[i]
				if (!row.robust) continue
				if (rejected[i]) {
					robustWeights[i] = 0.0
					continue
				}
				val r = abs(dot(row.coefficients, p) - row.target)
				robustWeights[i] = when {
					r <= HUBER_DELTA -> 1.0
					r >= REJECT_DELTA -> 0.0
					else -> HUBER_DELTA / r
				}
				if (row.kind.isFoot() && robustWeights[i] > 0.0) {
					footSumSq += r * r
					footCount++
				}
			}
			footError = if (footCount > 0) sqrt(footSumSq / footCount).toFloat() else 0f
			onEpoch(epoch + 1, epochs, footError, lengthsFor(p, params, currentLengths))
		}

		// Clamp to the bone limits; when a clamp bites, fix that parameter and re-solve the rest.
		val fixed = BooleanArray(m)
		val fixedValues = DoubleArray(m)
		var clamped = false
		for (k in 0 until m) {
			val c = p[k].coerceIn(params[k].minValue, params[k].maxValue)
			if (c != p[k]) {
				fixed[k] = true
				fixedValues[k] = c
				p[k] = c
				clamped = true
			}
		}
		while (clamped) {
			p = solve(rows, robustWeights, params, fixed, fixedValues)
			clamped = false
			for (k in 0 until m) {
				if (fixed[k]) {
					p[k] = fixedValues[k]
					continue
				}
				val c = p[k].coerceIn(params[k].minValue, params[k].maxValue)
				if (c != p[k]) {
					fixed[k] = true
					fixedValues[k] = c
					p[k] = c
					clamped = true
				}
			}
		}

		if (fixed.any { it }) {
			// Publish the clamped solution so the displayed proportions match the applied ones.
			var footSumSq = 0.0
			var footCount = 0
			for (i in rows.indices) {
				val row = rows[i]
				if (!row.kind.isFoot() || robustWeights[i] <= 0.0) continue
				val r = dot(row.coefficients, p) - row.target
				footSumSq += r * r
				footCount++
			}
			footError = if (footCount > 0) sqrt(footSumSq / footCount).toFloat() else 0f
			onEpoch(epochs, epochs, footError, lengthsFor(p, params, currentLengths))
		}

		var admissibleFootRows = 0
		var inlierFootRows = 0
		for (i in rows.indices) {
			// Only absolute sole rows vouch for floor contact; ankle-difference rows are relative
			// and stay inliers when both feet are uniformly off the floor.
			if (rows[i].kind != RowKind.FOOT || rejected[i]) continue
			admissibleFootRows++
			if (robustWeights[i] > 0.0) inlierFootRows++
		}
		check(admissibleFootRows > 0 && inlierFootRows >= MIN_FOOT_INLIER_FRACTION * admissibleFootRows) {
			"AutoBone fit failed: only $inlierFootRows of $admissibleFootRows admissible foot-contact rows " +
				"are inliers (need at least ${MIN_FOOT_INLIER_FRACTION * 100f}%)"
		}

		check(footError <= MAX_FINAL_ERROR) {
			"AutoBone fit failed: foot-floor error ${"%.2f".format(footError * 100f)} cm exceeds ${MAX_FINAL_ERROR * 100f} cm"
		}

		val lengths = lengthsFor(p, params, currentLengths)
		return AutoBoneResult(
			lengths = lengths,
			proportions = ADJUSTABLE_BONES.associate { it.name to lengths.getValue(it) },
			height = lengths.height(),
			footRmsError = footError,
			diagnostics = diagnostics(rows, robustWeights, params, fixed, fixedValues, p, lengths, prior, measured, frames.size, selectedFrames.size),
		)
	}

	private fun diagnostics(
		rows: List<ResidualRow>,
		robustWeights: DoubleArray,
		params: List<Param>,
		fixed: BooleanArray,
		fixedValues: DoubleArray,
		p: DoubleArray,
		lengths: Map<SkeletonBone, Float>,
		prior: Map<SkeletonBone, Float>,
		measured: Set<SkeletonBone>,
		framesTotal: Int,
		framesUsed: Int,
	): AutoBoneDiagnostics {
		val m = params.size
		val (h, _) = normalEquations(rows, robustWeights, params, fixed, fixedValues)
		val priorDeviation = HashMap<SkeletonBone, Float>()
		val posteriorStd = HashMap<SkeletonBone, Float>()
		val constrainedBones = HashSet<SkeletonBone>()
		val clampedBones = HashSet<SkeletonBone>()
		// Information the measurement rows carry about each parameter (without the prior). A
		// parameter with none simply stays at the prior, so its posterior std is the prior sigma
		// and it must not be reported as poorly determined by the recording.
		val rowInformation = DoubleArray(m)
		for (i in rows.indices) {
			val w = rows[i].weight * robustWeights[i]
			if (w == 0.0) continue
			val coefficients = rows[i].coefficients
			for (k in 0 until m) rowInformation[k] += w * coefficients[k] * coefficients[k]
		}
		for (k in 0 until m) {
			val param = params[k]
			val paramStd: Double
			if (fixed[k]) {
				// The 1e12 diagonal used to hold the parameter at its limit is not measurement
				// precision: report the bone as clamped and fall back to its prior uncertainty.
				clampedBones.addAll(param.bones)
				paramStd = param.sigma
			} else {
				val unit = DoubleArray(m)
				unit[k] = 1.0
				val column = solveSymmetricPositiveDefinite(h, unit)
				paramStd = sqrt(max(column[k], 0.0))
			}
			for (i in param.bones.indices) {
				val bone = param.bones[i]
				priorDeviation[bone] = lengths.getValue(bone) - prior.getValue(bone)
				posteriorStd[bone] = (paramStd * param.weights[i]).toFloat()
			}
			val priorPrecision = 1.0 / (param.sigma * param.sigma)
			if (rowInformation[k] >= CONSTRAINT_MIN_INFO_RATIO * priorPrecision) {
				constrainedBones.addAll(param.bones)
			}
		}

		var posSumSq = 0.0
		var posCount = 0
		var footCount = 0
		for (i in rows.indices) {
			val row = rows[i]
			if (robustWeights[i] <= 0.0) continue
			when (row.kind) {
				RowKind.FOOT, RowKind.FOOT_DIFFERENCE -> footCount++

				RowKind.POSITION -> {
					val r = dot(row.coefficients, p) - row.target
					posSumSq += r * r
					posCount++
				}
			}
		}
		val positionRms = if (posCount > 0) sqrt(posSumSq / posCount).toFloat() else 0f
		return AutoBoneDiagnostics(
			measuredBones = measured,
			constrainedBones = constrainedBones,
			clampedBones = clampedBones,
			posteriorStd = posteriorStd,
			priorDeviation = priorDeviation,
			positionRmsError = positionRms,
			framesTotal = framesTotal,
			framesUsed = framesUsed,
			footRows = footCount,
			positionRows = posCount,
		)
	}

	/** Adjustable bones whose rotation is measured in at least half of the recorded frames. */
	private fun measuredBones(frames: List<AutoBoneFrame>): Set<SkeletonBone> {
		val result = HashSet<SkeletonBone>()
		for (bone in ADJUSTABLE_BONES) {
			val parts = BONE_ROTATION_PARTS[bone] ?: continue
			var activeFrames = 0
			for (frame in frames) {
				if (parts.any { frame.bones[it]?.isRotationActive == true }) activeFrames++
			}
			if (activeFrames * 2 >= frames.size) result.add(bone)
		}
		return result
	}

	private fun buildParams(prior: Map<SkeletonBone, Float>, measured: Set<SkeletonBone>): List<Param> {
		val params = ArrayList<Param>()
		// Chain bones: tie consecutive unmeasured bones into a shared scale on the prior.
		var i = 0
		while (i < CHAIN_BONE_ORDER.size) {
			if (CHAIN_BONE_ORDER[i] in measured) {
				params.add(singleParam(CHAIN_BONE_ORDER[i], prior, PRIOR_REL_SIGMA_MEASURED))
				i++
				continue
			}
			var j = i
			while (j < CHAIN_BONE_ORDER.size && CHAIN_BONE_ORDER[j] !in measured) j++
			val run = CHAIN_BONE_ORDER.subList(i, j)
			if (run.size == 1) {
				params.add(singleParam(run[0], prior, PRIOR_REL_SIGMA_UNMEASURED))
			} else {
				params.add(groupParam(run, prior))
			}
			i = j
		}
		// Hip width and arms.
		for (bone in ADJUSTABLE_BONES) {
			if (bone in CHAIN_BONE_ORDER) continue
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
		return Param(
			bones = bones,
			weights = weights,
			center = 1.0,
			sigma = PRIOR_REL_SIGMA_GROUP,
			minValue = minValue,
			maxValue = maxValue,
		)
	}

	private class EffectiveTorso(
		val frame: AutoBoneFrame,
		/** Height uncertainty (meters) caused by the imputed torso rotations of this frame. */
		val torsoNoise: Float,
		/** Whether the bend of the imputed torso is small enough to trust the foot rows. */
		val torsoUsable: Boolean,
		/** Whether the torso bend is large enough that the foot rows must be screened first. */
		val tentative: Boolean,
	)

	/**
	 * Rebuilds the rotations of unmeasured torso bones from the measured bones around them, instead
	 * of using the recorded imputed ones: the spine processor pulls the imputed waist towards the
	 * leg rotations, which would bias the fit. Also returns how uncertain that reconstruction is.
	 */
	private fun effectiveFrame(frame: AutoBoneFrame, prior: Map<SkeletonBone, Float>): EffectiveTorso {
		val active = BooleanArray(SPINE_CHAIN.size) { i ->
			frame.bones[SPINE_CHAIN[i]]?.isRotationActive == true
		}
		if (active.all { it }) return EffectiveTorso(frame, 0f, true, false)

		val outBones = bodyPartMap<RecordedBone>()
		for ((part, rec) in frame.bones) outBones[part] = rec
		val bentLegs = legsAreBent(frame)
		var noise = 0f
		var usable = true
		var tentative = false
		var i = 0
		while (i < SPINE_CHAIN.size) {
			if (active[i]) {
				i++
				continue
			}
			val runStart = i
			while (i < SPINE_CHAIN.size && !active[i]) i++
			val runEnd = i - 1
			val topIndex = runStart - 1
			val bottomIndex = runEnd + 1
			if (topIndex < 0 || bottomIndex >= SPINE_CHAIN.size) {
				// A run touching UPPER_CHEST or HIP has no measured rotation on one side, so its
				// recorded rotation is an imputation (e.g. from the spine processor) that cannot be
				// reconstructed. Trusting it with zero noise would let a bent or missing chest/hip
				// tracker drag the whole fit, so discard this frame's torso measurements.
				usable = false
				continue
			}

			val topRot = frame.bones[SPINE_CHAIN[topIndex]]?.rotation ?: continue
			val bottomRot = frame.bones[SPINE_CHAIN[bottomIndex]]?.rotation ?: continue
			val spanParts = SPINE_CHAIN.subList(topIndex, bottomIndex + 1)
			val spanLengths = DoubleArray(spanParts.size) { k ->
				prior[SPINE_BONE.getValue(spanParts[k])]?.toDouble() ?: 0.0
			}
			// Spread the bend evenly over the unmeasured joints of the run (a spine bends roughly
			// equally per joint, not per bone length; weighting by bone centers biases the torso
			// height whenever the torso leans).
			val jointSpan = (bottomIndex - topIndex).toFloat()
			if (jointSpan <= 0f) continue
			for (k in runStart..runEnd) {
				val u = ((k - topIndex) / jointSpan).coerceIn(0f, 1f)
				val part = SPINE_CHAIN[k]
				val rec = frame.bones[part] ?: continue
				outBones[part] = rec.copy(rotation = topRot.interpR(bottomRot, u))
			}

			// Worst-case vertical span change of the reconstructed run, scaled down to a typical error.
			val runLength = (1 until spanLengths.size - 1).sumOf { spanLengths[it] }
			val topDown = topRot.sandwich(Vector3(0f, -1f, 0f)).y
			val bottomDown = bottomRot.sandwich(Vector3(0f, -1f, 0f)).y
			noise += IMPUTED_TORSO_UNCERTAINTY_FRACTION * 0.5f * runLength.toFloat() * abs(topDown - bottomDown)

			val relativeDot = abs(topRot.dot(bottomRot)).coerceIn(0f, 1f).toDouble()
			val bend = 2.0 * kotlin.math.acos(relativeDot)
			if (bend > MAX_IMPUTED_TORSO_BEND) {
				usable = false
			} else if (bend > TENTATIVE_TORSO_BEND) {
				if (bentLegs) tentative = true else usable = false
			}
		}
		return EffectiveTorso(AutoBoneFrame(frame.floorLevel, frame.skeletonHeight, outBones), noise, usable, tentative)
	}

	/** Minimum pose change (rotation or head movement) for a frame to count as a new sample. */
	private const val MIN_POSE_CHANGE_ANGLE = 1.0 * Math.PI / 180.0
	private const val MIN_POSE_CHANGE_POSITION = 0.003f

	private fun poseChanged(previous: AutoBoneFrame, current: AutoBoneFrame): Boolean {
		val prevHead = previous.bones[BodyPart.HEAD]?.position ?: return true
		val curHead = current.bones[BodyPart.HEAD]?.position ?: return true
		if ((curHead - prevHead).len() > MIN_POSE_CHANGE_POSITION) return true
		for (part in CHAIN_PARTS + ARM_PARTS) {
			val a = previous.bones[part]?.takeIf { it.isRotationActive } ?: continue
			val b = current.bones[part]?.takeIf { it.isRotationActive } ?: continue
			val dot = abs(a.rotation.dot(b.rotation)).coerceIn(0f, 1f).toDouble()
			if (2.0 * kotlin.math.acos(dot) > MIN_POSE_CHANGE_ANGLE) return true
		}
		return false
	}

	/** Whether at least one measured leg has its knee bent enough to be informative. */
	private fun legsAreBent(frame: AutoBoneFrame): Boolean {
		val pairs = arrayOf(
			BodyPart.LEFT_UPPER_LEG to BodyPart.LEFT_LOWER_LEG,
			BodyPart.RIGHT_UPPER_LEG to BodyPart.RIGHT_LOWER_LEG,
		)
		for ((upperPart, lowerPart) in pairs) {
			val upper = frame.bones[upperPart]?.takeIf { it.isRotationActive } ?: continue
			val lower = frame.bones[lowerPart]?.takeIf { it.isRotationActive } ?: continue
			val upperDown = upper.rotation.sandwich(Vector3(0f, -1f, 0f))
			val lowerDown = lower.rotation.sandwich(Vector3(0f, -1f, 0f))
			val dot = upperDown.dot(lowerDown).coerceIn(-1f, 1f).toDouble()
			if (kotlin.math.acos(dot) > BENT_LEG_KNEE_ANGLE) return true
		}
		return false
	}

	private fun lengthsFor(
		p: DoubleArray,
		params: List<Param>,
		base: Map<SkeletonBone, Float>,
	): Map<SkeletonBone, Float> {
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
	 * Adds the residuals of one frame to [rows]: the planted feet against the floor and, for bones
	 * with a measured position, their predicted position against the measurement.
	 */
	private fun addFrameRows(
		frame: AutoBoneFrame,
		effective: EffectiveTorso,
		params: List<Param>,
		baseLengths: Map<SkeletonBone, Float>,
		p0: DoubleArray,
		rows: MutableList<ResidualRow>,
	) {
		val head = frame.bones[BodyPart.HEAD] ?: return
		if (!head.isPositionActive || head.position == null) return

		val m = params.size

		fun evaluate(p: DoubleArray): ComputedSkeleton = chainSkeleton(effective.frame, lengthsFor(p, params, baseLengths))

		val base = evaluate(p0)
		val perturbed = Array(m) { k ->
			val pp = p0.copyOf()
			pp[k] += LINEAR_STEP
			evaluate(pp)
		}

		// Foot-floor contact for the feet that are planted (low acceleration) and flat. Frames whose
		// imputed torso bends moderately (seated/squatting poses) keep their rows, weighted by the
		// torso height uncertainty in addFootRows; only strongly bent frames are ignored.
		if (effective.torsoUsable) {
			addFootRows(frame, effective, base, perturbed, params, p0, rows)
		}

		// Positional trackers: predicted bone position against the measured one. The prediction is
		// only usable when every rotation of the chain leading to the part is measured: an imputed
		// forearm, for example, takes the controller's rotation instead of the real forearm's.
		val positionWeight = 1.0 / (POSITION_SIGMA * POSITION_SIGMA)
		for ((part, rec) in frame.bones) {
			if (part == BodyPart.HEAD || !rec.isPositionActive) continue
			val measured = rec.position ?: continue
			if (!positionChainMeasured(frame, part)) continue
			val basePos = base[part]?.headPosition ?: continue
			for (component in 0 until 3) {
				val baseValue = basePos.component(component).toDouble()
				val coefficients = DoubleArray(m)
				var valid = true
				for (k in 0 until m) {
					val p = perturbed[k][part]?.headPosition
					if (p == null) {
						valid = false
						break
					}
					coefficients[k] = (p.component(component) - baseValue) / LINEAR_STEP
				}
				if (!valid) continue
				var target = measured.component(component).toDouble() - baseValue
				for (k in 0 until m) target += coefficients[k] * p0[k]
				rows.add(ResidualRow(coefficients, target, positionWeight, robust = true, kind = RowKind.POSITION))
			}
		}
	}

	/**
	 * Adds the planted ankle-foot rows of a frame: each ankle at floor level, weighted by the
	 * uncertainty of the (possibly imputed) torso height, and the height difference between both
	 * ankles, which is independent of the torso.
	 */
	private fun addFootRows(
		frame: AutoBoneFrame,
		effective: EffectiveTorso,
		base: ComputedSkeleton,
		perturbed: Array<ComputedSkeleton>,
		params: List<Param>,
		p0: DoubleArray,
		rows: MutableList<ResidualRow>,
	) {
		val m = params.size
		val torsoNoise = effective.torsoNoise
		val footVariance = FLOOR_SIGMA * FLOOR_SIGMA + torsoNoise * torsoNoise
		val footRows = ArrayList<FootObservation>(2)
		for ((anklePart, footPart) in FEET) {
			val contact = plantedWeight(frame, footPart, anklePart)
			if (contact < MIN_CONTACT_WEIGHT) continue
			val flat = footFlatWeight(frame, footPart)
			if (flat < MIN_CONTACT_WEIGHT) continue
			val baseY = base[anklePart]?.tailPosition?.y?.toDouble() ?: continue
			val coefficients = DoubleArray(m)
			var valid = true
			for (k in 0 until m) {
				val y = perturbed[k][anklePart]?.tailPosition?.y?.toDouble()
				if (y == null) {
					valid = false
					break
				}
				coefficients[k] = (y - baseY) / LINEAR_STEP
			}
			if (!valid) continue

			// Ankle Y is affine: y(p) = baseY + Σ c_k (p_k - p0_k). Setting y(p) = floor gives
			// Σ c_k p_k = floor - baseY + Σ c_k p0_k.
			val interior = frame.floorLevel.toDouble() - baseY
			val quality = contact * flat
			var target = interior
			for (k in 0 until m) target += coefficients[k] * p0[k]
			rows.add(
				ResidualRow(
					coefficients,
					target,
					quality / footVariance,
					robust = true,
					kind = RowKind.FOOT,
					tentative = effective.tentative,
				),
			)
			footRows.add(FootObservation(coefficients, interior, quality))
		}
		// Difference between both planted ankles: any error in the imputed torso rotations is common
		// to both ankles and cancels.
		if (footRows.size == 2) {
			val left = footRows[0]
			val right = footRows[1]
			val coefficients = DoubleArray(m) { left.coefficients[it] - right.coefficients[it] }
			var target = left.interior - right.interior
			for (k in 0 until m) target += coefficients[k] * p0[k]
			val quality = min(left.quality, right.quality)
			rows.add(
				ResidualRow(
					coefficients,
					target,
					quality / (2.0 * FLOOR_SIGMA * FLOOR_SIGMA),
					robust = true,
					kind = RowKind.FOOT_DIFFERENCE,
					tentative = effective.tentative,
				),
			)
		}
	}

	/**
	 * Whether the predicted head position of [part] only depends on measured rotations. NECK counts
	 * as measured when UPPER_CHEST is, because the neck processor copies the chest rotation.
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

	/** Total quality of both feet's contacts, used to pick the best frame of a similar-pose cluster. */
	private fun footContactQuality(frame: AutoBoneFrame): Double {
		var quality = 0.0
		for ((anklePart, footPart) in FEET) {
			quality += plantedWeight(frame, footPart, anklePart) * footFlatWeight(frame, footPart)
		}
		return quality
	}

	/** Weight of a foot's floor-contact row: 1 when still, dropping as the foot moves. */
	private fun plantedWeight(frame: AutoBoneFrame, foot: BodyPart, lowerLeg: BodyPart): Double {
		val rec = frame.bones[foot]?.takeIf { it.isAccelerationActive }
			?: frame.bones[lowerLeg]?.takeIf { it.isAccelerationActive }
			?: return 1.0
		val ratio = (rec.acceleration.len() / PLANTED_ACCELERATION).toDouble()
		return 1.0 / (1.0 + ratio * ratio)
	}

	/** Weight of a foot's floor row: 1 when the recorded foot is flat, dropping as it tilts. */
	private fun footFlatWeight(frame: AutoBoneFrame, footPart: BodyPart): Double {
		val rec = frame.bones[footPart] ?: return 1.0
		if (!rec.isRotationActive) return 1.0
		val direction = rec.rotation.sandwich(Vector3(0f, 0f, -1f))
		val pitch = asin(direction.y.coerceIn(-1f, 1f))
		val normalized = (pitch / FOOT_FLAT_TOLERANCE).toDouble()
		return 1.0 / (1.0 + normalized * normalized)
	}

	private fun Vector3.component(component: Int): Float = when (component) {
		0 -> x
		1 -> y
		else -> z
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

	/** Builds the normal equations of the weighted rows and the anthropometric prior. */
	private fun normalEquations(
		rows: List<ResidualRow>,
		robustWeights: DoubleArray,
		params: List<Param>,
		fixed: BooleanArray,
		fixedValues: DoubleArray,
	): Pair<Array<DoubleArray>, DoubleArray> {
		val m = params.size
		val h = Array(m) { DoubleArray(m) }
		val g = DoubleArray(m)

		for (i in rows.indices) {
			val w = rows[i].weight * robustWeights[i]
			if (w == 0.0) continue
			val row = rows[i]
			for (a in 0 until m) {
				val ca = w * row.coefficients[a]
				g[a] += ca * row.target
				for (b in 0..a) h[a][b] += ca * row.coefficients[b]
			}
		}

		for (k in 0 until m) {
			if (fixed[k]) {
				h[k][k] += FIXED_WEIGHT
				g[k] += FIXED_WEIGHT * fixedValues[k]
			} else {
				val sigma = params[k].sigma
				val lambda = 1.0 / (sigma * sigma)
				h[k][k] += lambda
				g[k] += lambda * params[k].center
			}
			for (j in 0 until k) h[j][k] = h[k][j]
		}
		return h to g
	}

	/**
	 * Solves the weighted normal equations with the anthropometric prior and Huber/rejection
	 * reweighting of every row allowed by [allowed], leaving the other rows out.
	 */
	private fun robustFit(
		rows: List<ResidualRow>,
		allowed: BooleanArray,
		params: List<Param>,
		epochs: Int,
	): DoubleArray {
		val m = params.size
		val weights = DoubleArray(rows.size) { i -> if (allowed[i]) 1.0 else 0.0 }
		var p = DoubleArray(m) { params[it].center }
		repeat(epochs) {
			p = solve(rows, weights, params, BooleanArray(m), DoubleArray(m))
			for (i in rows.indices) {
				if (!allowed[i] || !rows[i].robust) continue
				val row = rows[i]
				val r = abs(dot(row.coefficients, p) - row.target)
				weights[i] = when {
					r <= HUBER_DELTA -> 1.0
					r >= REJECT_DELTA -> 0.0
					else -> HUBER_DELTA / r
				}
			}
		}
		return p
	}

	/** Solves the weighted normal equations with the anthropometric prior. */
	private fun solve(
		rows: List<ResidualRow>,
		robustWeights: DoubleArray,
		params: List<Param>,
		fixed: BooleanArray,
		fixedValues: DoubleArray,
	): DoubleArray {
		val (h, g) = normalEquations(rows, robustWeights, params, fixed, fixedValues)
		return solveSymmetricPositiveDefinite(h, g)
	}

	/** Solves H x = g for symmetric positive definite H using Cholesky decomposition. */
	private fun solveSymmetricPositiveDefinite(h: Array<DoubleArray>, g: DoubleArray): DoubleArray {
		val n = g.size
		val l = Array(n) { DoubleArray(n) }
		for (i in 0 until n) {
			for (j in 0..i) {
				var sum = h[i][j]
				for (k in 0 until j) sum -= l[i][k] * l[j][k]
				l[i][j] = if (i == j) sqrt(max(sum, 1e-12)) else sum / l[j][j]
			}
		}
		val y = DoubleArray(n)
		for (i in 0 until n) {
			var sum = g[i]
			for (k in 0 until i) sum -= l[i][k] * y[k]
			y[i] = sum / l[i][i]
		}
		val x = DoubleArray(n)
		for (i in n - 1 downTo 0) {
			var sum = y[i]
			for (k in i + 1 until n) sum -= l[k][i] * x[k]
			x[i] = sum / l[i][i]
		}
		return x
	}

	private fun dot(a: DoubleArray, b: DoubleArray): Double {
		var sum = 0.0
		for (i in a.indices) sum += a[i] * b[i]
		return sum
	}
}
