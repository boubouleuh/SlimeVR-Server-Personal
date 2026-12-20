package dev.slimevr.autobone

import dev.slimevr.skeleton.BONE_SPECS
import dev.slimevr.skeleton.BoneInput
import dev.slimevr.skeleton.ComputedSkeleton
import dev.slimevr.skeleton.InputSkeleton
import dev.slimevr.skeleton.bodyPartMap
import dev.slimevr.skeleton.buildBones
import dev.slimevr.skeleton.clampBoneValue
import dev.slimevr.skeleton.height
import dev.slimevr.skeleton.toBoneOffsets
import io.github.axisangles.ktmath.Vector3
import solarxr_protocol.datatypes.BodyPart
import solarxr_protocol.rpc.SkeletonBone
import kotlin.math.abs
import kotlin.math.max
import kotlin.math.sqrt

data class AutoBoneResult(
	/** Every bone length after the fit, in meters. */
	val lengths: Map<SkeletonBone, Float>,
	/** Fitted proportions to write into the user config, keyed by [SkeletonBone.name]. */
	val proportions: Map<String, Float>,
	/** Standing height (eye height) implied by the fitted lengths. */
	val height: Float,
	/** Root mean square foot-to-floor residual of the planted frames, in meters. */
	val footRmsError: Float,
)

/**
 * Fits body proportions to a recording of tracker poses by linear least squares.
 *
 * For fixed recorded rotations the forward kinematics of the skeleton is affine in the bone lengths:
 * every bone position is a linear combination of the (adjustable) lengths. The predicted ankle
 * heights are therefore linear in the lengths, so fitting the skeleton to the floor while staying
 * near anthropometric priors is a regularized linear least squares problem, solved directly.
 *
 * A foot is treated as planted when its recorded acceleration is low; planted ankles must touch the
 * floor (`ankleY(x) - floor`). Bones with a measured position add `position(x) - measured` rows.
 * An anthropometric prior keeps the under-determined directions near the expected proportions, and
 * the planted-foot rows are reweighted with the Huber loss (IRLS) to reject outliers.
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

	/** Ankle body part to the foot tracker whose acceleration tells whether it is planted. */
	private val FEET = arrayOf(
		BodyPart.LEFT_LOWER_LEG to BodyPart.LEFT_FOOT,
		BodyPart.RIGHT_LOWER_LEG to BodyPart.RIGHT_FOOT,
	)

	/** Acceleration (m/s²) at which a foot's planted weight drops to one half. */
	private const val PLANTED_ACCELERATION = 0.5f

	/** Foot-floor rows below this planted weight are ignored. */
	private const val MIN_CONTACT_WEIGHT = 0.05

	/** Standard deviation of the prior, as a fraction of a bone's allowed range in [BONE_SPECS]. */
	private const val PRIOR_SIGMA_FRACTION = 0.1f

	/** Weight of the anthropometric prior relative to one residual row. */
	private const val PRIOR_WEIGHT = 0.01f

	/**
	 * Stronger prior weight for the legs. Their split is the least determined by the foot-floor
	 * data (it drifts to very long thighs and short shins under torso-interpolation errors), so the
	 * expected proportion is trusted more there.
	 */
	private const val LEG_PRIOR_WEIGHT = 0.05f

	/** Huber threshold for the planted-foot residuals, in meters. */
	private const val HUBER_DELTA = 0.02f

	/** Weight of each positional-tracker residual component. */
	private const val POSITION_WEIGHT = 1.0

	/** A fit worse than this RMS foot-floor error is rejected instead of being applied. */
	private const val MAX_FINAL_ERROR = 0.03f

	/** Perturbation used to measure the affine coefficients of the forward model. */
	private const val LINEAR_STEP = 1.0

	private const val DEFAULT_EPOCHS = 12

	private const val FIXED_WEIGHT = 1e12

	private data class ResidualRow(
		val coefficients: DoubleArray,
		val target: Double,
		/** Weight from the planted-foot acceleration (or 1 for positional rows). */
		val baseWeight: Double,
		/** Foot-floor rows are Huber-reweighted during IRLS; positional rows are not. */
		val robust: Boolean,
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

		val n = ADJUSTABLE_BONES.size
		val x0 = DoubleArray(n) { i -> currentLengths.getValue(ADJUSTABLE_BONES[i]).toDouble() }
		val priorValues = DoubleArray(n) { i -> prior.getValue(ADJUSTABLE_BONES[i]).toDouble() }
		val sigma = DoubleArray(n) { i ->
			val spec = BONE_SPECS.getValue(ADJUSTABLE_BONES[i])
			((spec.max - spec.min) * PRIOR_SIGMA_FRACTION).toDouble()
		}

		// The forward model is affine in the lengths, so its coefficients are built once.
		val rows = ArrayList<ResidualRow>()
		for (frame in frames) addFrameRows(frame, currentLengths, x0, rows)
		require(rows.any { it.robust }) { "Recording has no usable head position or planted foot contact." }

		var x = x0.copyOf()
		val robustWeights = DoubleArray(rows.size) { 1.0 }
		val stats = StatsCalculator()
		var epochError = Float.MAX_VALUE

		for (epoch in 0 until epochs) {
			x = solve(rows, robustWeights, priorValues, sigma, BooleanArray(n), DoubleArray(n))

			// Huber reweighting of the planted-foot residuals.
			stats.reset()
			for (i in rows.indices) {
				if (!rows[i].robust) continue
				val r = dot(rows[i].coefficients, x) - rows[i].target
				val absR = abs(r)
				val delta = HUBER_DELTA.toDouble()
				robustWeights[i] = if (absR <= delta) 1.0 else delta / absR
				stats.addValue((r * r).toFloat())
			}
			epochError = sqrt(stats.mean).toFloat()
			onEpoch(epoch + 1, epochs, epochError, toLengths(x, currentLengths))
		}

		// Clamp to bone limits; when a clamp bites, fix that bone and re-solve the rest.
		val fixed = BooleanArray(n)
		val fixedValues = DoubleArray(n)
		var clamped = false
		for (i in 0 until n) {
			val c = clampBoneValue(ADJUSTABLE_BONES[i], x[i].toFloat()).toDouble()
			if (c != x[i]) {
				fixed[i] = true
				fixedValues[i] = c
				x[i] = c
				clamped = true
			}
		}
		while (clamped) {
			x = solve(rows, robustWeights, priorValues, sigma, fixed, fixedValues)
			clamped = false
			for (i in 0 until n) {
				if (fixed[i]) {
					x[i] = fixedValues[i]
					continue
				}
				val c = clampBoneValue(ADJUSTABLE_BONES[i], x[i].toFloat()).toDouble()
				if (c != x[i]) {
					fixed[i] = true
					fixedValues[i] = c
					x[i] = c
					clamped = true
				}
			}
		}

		if (fixed.any { it }) {
			// Publish the clamped solution so the displayed proportions match the applied ones.
			stats.reset()
			for (i in rows.indices) {
				if (!rows[i].robust) continue
				val r = dot(rows[i].coefficients, x) - rows[i].target
				stats.addValue((r * r).toFloat())
			}
			epochError = sqrt(stats.mean).toFloat()
			onEpoch(epochs, epochs, epochError, toLengths(x, currentLengths))
		}

		check(epochError <= MAX_FINAL_ERROR) {
			"AutoBone fit failed: foot-floor error ${"%.2f".format(epochError * 100f)} cm exceeds ${MAX_FINAL_ERROR * 100f} cm"
		}

		val lengths = toLengths(x, currentLengths)
		return AutoBoneResult(
			lengths = lengths,
			proportions = ADJUSTABLE_BONES.associate { it.name to lengths.getValue(it) },
			height = lengths.height(),
			footRmsError = epochError,
		)
	}

	/**
	 * Adds the residuals of one frame to [rows]: the planted feet against the floor and, for bones
	 * with a measured position, their predicted position against the measurement.
	 */
	private fun addFrameRows(
		frame: AutoBoneFrame,
		baseLengths: Map<SkeletonBone, Float>,
		x0: DoubleArray,
		rows: MutableList<ResidualRow>,
	) {
		val head = frame.bones[BodyPart.HEAD] ?: return
		if (!head.isPositionActive || head.position == null) return

		val n = ADJUSTABLE_BONES.size
		val lengthMap = HashMap(baseLengths)

		fun evaluate(x: DoubleArray): ComputedSkeleton {
			for (i in 0 until n) lengthMap[ADJUSTABLE_BONES[i]] = x[i].toFloat()
			return chainSkeleton(frame, lengthMap)
		}

		val base = evaluate(x0)
		val perturbed = Array(n) { i ->
			val xp = x0.copyOf()
			xp[i] += LINEAR_STEP
			evaluate(xp)
		}

		// Foot-floor contact for the feet that are planted (low acceleration).
		for ((anklePart, footPart) in FEET) {
			val weight = plantedWeight(frame, footPart, anklePart)
			if (weight < MIN_CONTACT_WEIGHT) continue
			val baseY = base[anklePart]?.tailPosition?.y?.toDouble() ?: continue
			val coefficients = DoubleArray(n)
			var valid = true
			for (i in 0 until n) {
				val y = perturbed[i][anklePart]?.tailPosition?.y?.toDouble()
				if (y == null) {
					valid = false
					break
				}
				coefficients[i] = (y - baseY) / LINEAR_STEP
			}
			if (!valid) continue

			// Ankle Y is affine: y(x) = baseY + Σ c_i (x_i - x0_i). Setting y(x) = floor gives
			// Σ c_i x_i = floor - baseY + Σ c_i x0_i.
			var target = frame.floorLevel.toDouble() - baseY
			for (i in 0 until n) target += coefficients[i] * x0[i]
			rows.add(ResidualRow(coefficients, target, weight, robust = true))
		}

		// Positional trackers: predicted bone position against the measured one.
		for ((part, rec) in frame.bones) {
			if (part == BodyPart.HEAD || !rec.isPositionActive) continue
			val measured = rec.position ?: continue
			val basePos = base[part]?.headPosition ?: continue
			for (component in 0 until 3) {
				val baseValue = basePos.component(component).toDouble()
				val coefficients = DoubleArray(n)
				var valid = true
				for (i in 0 until n) {
					val p = perturbed[i][part]?.headPosition
					if (p == null) {
						valid = false
						break
					}
					coefficients[i] = (p.component(component) - baseValue) / LINEAR_STEP
				}
				if (!valid) continue
				var target = measured.component(component).toDouble() - baseValue
				for (i in 0 until n) target += coefficients[i] * x0[i]
				rows.add(ResidualRow(coefficients, target, POSITION_WEIGHT, robust = false))
			}
		}
	}

	/** Weight of a foot's floor-contact row: 1 when still, dropping as the foot moves. */
	private fun plantedWeight(frame: AutoBoneFrame, foot: BodyPart, lowerLeg: BodyPart): Double {
		val rec = frame.bones[foot]?.takeIf { it.isAccelerationActive }
			?: frame.bones[lowerLeg]?.takeIf { it.isAccelerationActive }
			?: return 1.0
		val ratio = (rec.acceleration.len() / PLANTED_ACCELERATION).toDouble()
		return 1.0 / (1.0 + ratio * ratio)
	}

	private fun Vector3.component(component: Int): Float = when (component) {
		0 -> x
		1 -> y
		else -> z
	}

	/** Runs FK on the head-to-ankle chain of [frame] with the given [lengths]. */
	internal fun chainSkeleton(frame: AutoBoneFrame, lengths: Map<SkeletonBone, Float>): ComputedSkeleton {
		val offsets = toBoneOffsets(lengths)
		val inputs: InputSkeleton = bodyPartMap()
		for (part in CHAIN_PARTS) {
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

	/** Solves the weighted normal equations with the anthropometric prior. */
	private fun solve(
		rows: List<ResidualRow>,
		robustWeights: DoubleArray,
		prior: DoubleArray,
		sigma: DoubleArray,
		fixed: BooleanArray,
		fixedValues: DoubleArray,
	): DoubleArray {
		val n = prior.size
		val h = Array(n) { DoubleArray(n) }
		val g = DoubleArray(n)

		for (i in rows.indices) {
			val w = rows[i].baseWeight * robustWeights[i]
			if (w == 0.0) continue
			val row = rows[i]
			for (a in 0 until n) {
				val ca = w * row.coefficients[a]
				g[a] += ca * row.target
				for (b in 0..a) h[a][b] += ca * row.coefficients[b]
			}
		}

		for (i in 0 until n) {
			if (fixed[i]) {
				h[i][i] += FIXED_WEIGHT
				g[i] += FIXED_WEIGHT * fixedValues[i]
			} else {
				val bone = ADJUSTABLE_BONES[i]
				val weight = if (bone == SkeletonBone.UPPER_LEG || bone == SkeletonBone.LOWER_LEG) {
					LEG_PRIOR_WEIGHT
				} else {
					PRIOR_WEIGHT
				}
				val lambda = weight / (sigma[i] * sigma[i])
				h[i][i] += lambda
				g[i] += lambda * prior[i]
			}
			for (j in 0 until i) h[j][i] = h[i][j]
		}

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

	private fun toLengths(x: DoubleArray, base: Map<SkeletonBone, Float>): Map<SkeletonBone, Float> {
		val result = HashMap(base)
		for (i in ADJUSTABLE_BONES.indices) result[ADJUSTABLE_BONES[i]] = x[i].toFloat()
		return result
	}
}
