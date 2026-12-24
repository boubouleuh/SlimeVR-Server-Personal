package dev.slimevr.autobone

import kotlin.math.abs
import kotlin.math.max
import kotlin.math.sqrt

// Robust linear least squares, solved directly with a Cholesky decomposition.

internal enum class RowKind { PRIOR, FOOT, FOOT_DIFFERENCE, STANCE, POSITION }

/** One linear equation `coefficients · x = target`. */
internal class Row(
	val coefficients: DoubleArray,
	val target: Double,
	/** Expected error of this equation, in the unit of [target]. */
	val sigma: Double,
	/** How much the measurement is believed to be what it claims, in [0, 1]. */
	val quality: Double,
	val kind: RowKind,
) {
	val weight: Double get() = quality / (sigma * sigma)

	fun residual(x: DoubleArray): Double {
		var sum = -target
		for (i in x.indices) sum += coefficients[i] * x[i]
		return sum
	}
}

/** Residuals beyond this many sigmas are down-weighted (Huber). */
private const val HUBER_SIGMAS = 2.0

/** Residuals beyond this many sigmas are inconsistent contacts and are dropped. */
private const val REJECT_SIGMAS = 5.0

private const val FIXED_WEIGHT = 1e12

internal fun robustWeight(row: Row, x: DoubleArray): Double {
	if (row.kind == RowKind.PRIOR) return 1.0
	val z = abs(row.residual(x)) / row.sigma
	return when {
		z <= HUBER_SIGMAS -> 1.0
		z >= REJECT_SIGMAS -> 0.0
		else -> HUBER_SIGMAS / z
	}
}

/** The normal matrix and vector of the weighted rows; [fixed] unknowns are held at their value. */
internal fun normalEquations(
	rows: List<Row>,
	robustWeights: DoubleArray,
	size: Int,
	fixed: Map<Int, Double> = emptyMap(),
): Pair<Array<DoubleArray>, DoubleArray> {
	val h = Array(size) { DoubleArray(size) }
	val g = DoubleArray(size)
	for (i in rows.indices) {
		val row = rows[i]
		val w = row.weight * robustWeights[i]
		if (w == 0.0) continue
		for (a in 0 until size) {
			val ca = w * row.coefficients[a]
			g[a] += ca * row.target
			for (b in 0 until size) h[a][b] += ca * row.coefficients[b]
		}
	}
	for ((k, value) in fixed) {
		h[k][k] += FIXED_WEIGHT
		g[k] += FIXED_WEIGHT * value
	}
	return h to g
}

/** Solves H x = g for symmetric positive definite H using a Cholesky decomposition. */
internal fun solveSymmetricPositiveDefinite(h: Array<DoubleArray>, g: DoubleArray): DoubleArray {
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
