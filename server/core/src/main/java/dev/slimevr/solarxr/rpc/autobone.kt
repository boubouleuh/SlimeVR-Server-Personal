package dev.slimevr.solarxr.rpc

import dev.slimevr.autobone.AutoBone
import dev.slimevr.autobone.AutoBoneRecorder
import dev.slimevr.autobone.AutoBoneRecordingFile
import dev.slimevr.autobone.AutoBoneResult
import dev.slimevr.autobone.RecordingState
import dev.slimevr.config.UserConfig
import dev.slimevr.config.UserConfigActions
import dev.slimevr.diagnostics.TrackingTrace
import dev.slimevr.logging.AppLogger
import dev.slimevr.sentry.ErrorReportingManager
import dev.slimevr.skeleton.BONE_SPECS
import dev.slimevr.skeleton.Skeleton
import dev.slimevr.skeleton.computeDefaultProportionsByBone
import dev.slimevr.skeleton.configToBoneValues
import dev.slimevr.skeleton.height
import dev.slimevr.skeleton.reportProportionsMethodUsage
import dev.slimevr.solarxr.SolarXRBridge
import dev.slimevr.solarxr.SolarXRBridgeBehaviour
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.flow.launchIn
import kotlinx.coroutines.flow.onEach
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext
import solarxr_protocol.rpc.AutoBoneApplyRequest
import solarxr_protocol.rpc.AutoBoneCancelRecordingRequest
import solarxr_protocol.rpc.AutoBoneEpochResponse
import solarxr_protocol.rpc.AutoBoneProcessRequest
import solarxr_protocol.rpc.AutoBoneProcessStatusResponse
import solarxr_protocol.rpc.AutoBoneProcessType
import solarxr_protocol.rpc.AutoBoneStopRecordingRequest
import solarxr_protocol.rpc.SkeletonBone
import solarxr_protocol.rpc.SkeletonPart

/**
 * Handles the AutoBone RPCs: recording tracker poses, fitting proportions and applying them.
 *
 * Recording progress is driven by [AutoBoneRecorder.status], which the skeleton updates from its
 * tick thread; the RPC layer forwards it to the client and streams an epoch response per iteration
 * while fitting.
 */
class AutoBoneBehaviour(
	private val skeleton: Skeleton,
	private val userConfig: UserConfig,
	private val errorReporting: ErrorReportingManager,
) : SolarXRBridgeBehaviour {
	private var lastResult: AutoBoneResult? = null

	override fun observe(receiver: SolarXRBridge) {
		val recorder = skeleton.autoBone
		val scope = receiver.context.scope

		var lastSentFrames = -1
		recorder.status
			.onEach { status ->
				when (status.state) {
					RecordingState.IDLE -> {}

					RecordingState.RECORDING -> {
						// Throttle progress to keep the RPC stream light.
						if (lastSentFrames < 0 || status.recordedFrames - lastSentFrames >= PROGRESS_STEP) {
							lastSentFrames = status.recordedFrames
							receiver.sendRpc(
								AutoBoneProcessStatusResponse(
									processType = AutoBoneProcessType.RECORD,
									current = status.recordedFrames.toUInt(),
									total = status.totalFrames.toUInt(),
									completed = false,
									success = false,
									eta = status.etaSeconds,
								),
							)
						}
					}

					RecordingState.COMPLETE -> {
						lastSentFrames = -1
						receiver.sendRpc(
							AutoBoneProcessStatusResponse(
								processType = AutoBoneProcessType.RECORD,
								current = status.recordedFrames.toUInt(),
								total = status.totalFrames.toUInt(),
								completed = true,
								success = status.recordedFrames > 0,
								eta = 0f,
							),
						)
					}

					RecordingState.CANCELLED -> {
						lastSentFrames = -1
						receiver.sendRpc(
							AutoBoneProcessStatusResponse(
								processType = AutoBoneProcessType.RECORD,
								current = 0u,
								total = status.totalFrames.toUInt(),
								completed = true,
								success = false,
								eta = -1f,
							),
						)
					}
				}
			}
			.launchIn(scope)

		receiver.rpcDispatcher.on<AutoBoneProcessRequest> { req ->
			when (req.processType) {
				AutoBoneProcessType.RECORD -> recorder.startRecording()

				AutoBoneProcessType.PROCESS -> processRecording(receiver)

				AutoBoneProcessType.SAVE -> receiver.sendRpc(
					AutoBoneProcessStatusResponse(
						processType = AutoBoneProcessType.SAVE,
						completed = true,
						success = false,
					),
				)

				AutoBoneProcessType.NONE -> {}
			}
		}.launchIn(scope)

		receiver.rpcDispatcher.on<AutoBoneStopRecordingRequest> {
			recorder.stopRecording()
		}.launchIn(scope)

		receiver.rpcDispatcher.on<AutoBoneCancelRecordingRequest> {
			recorder.cancelRecording()
		}.launchIn(scope)

		receiver.rpcDispatcher.on<AutoBoneApplyRequest> {
			applyResult(receiver)
		}.launchIn(scope)
	}

	private suspend fun processRecording(receiver: SolarXRBridge) {
		val frames = skeleton.autoBone.takeFrames()
		if (frames.isNullOrEmpty()) {
			AppLogger.skeleton.warn("[AutoBone] No recording to process")
			receiver.sendRpc(
				AutoBoneProcessStatusResponse(
					processType = AutoBoneProcessType.PROCESS,
					completed = true,
					success = false,
				),
			)
			return
		}

		// Keep the exact frames of the recording so the fit can be replayed offline.
		if (TrackingTrace.enabled) {
			try {
				val file = AutoBoneRecordingFile.newFile()
				withContext(Dispatchers.IO) { AutoBoneRecordingFile.write(frames, file) }
				AppLogger.skeleton.info("[AutoBone] Recording saved to $file")
			} catch (e: Exception) {
				AppLogger.skeleton.error(e, "[AutoBone] Failed to save recording")
			}
		}

		val userData = userConfig.context.state.value.data
		val currentLengths = configToBoneValues(userData.proportions)
		val prior = computeDefaultProportionsByBone(userData.userHeight)
			.mapKeys { (name, _) -> SkeletonBone.valueOf(name) }

		val success = try {
			val result = withContext(Dispatchers.Default) {
				AutoBone.process(frames, currentLengths, prior) { epoch, total, error, lengths ->
					receiver.sendRpc(epochResponse(epoch, total, error, lengths))
				}
			}
			lastResult = result
			AppLogger.skeleton.info(
				"[AutoBone] Fitted proportions in ${frames.size} frames, foot RMS error ${result.footRmsError} m, height ${result.height} m",
			)
			result.diagnostics?.let { diagnostics ->
				val details = AutoBone.ADJUSTABLE_BONES.joinToString(", ") { bone ->
					"%s %+.3f±%.3f".format(
						bone.name,
						diagnostics.priorDeviation[bone] ?: 0f,
						diagnostics.posteriorStd[bone] ?: 0f,
					)
				}
				AppLogger.skeleton.info(
					"[AutoBone] Diagnostics: measured=${diagnostics.measuredBones.sortedBy { it.ordinal }.joinToString(",") { it.name }}, " +
						"constrained=${diagnostics.constrainedBones.sortedBy { it.ordinal }.joinToString(",") { it.name }}, " +
						"frames ${diagnostics.framesUsed}/${diagnostics.framesTotal}, foot rows ${diagnostics.footRows}, " +
						"position rows ${diagnostics.positionRows}, position RMS %.4f m; deviation from prior (m) ± posterior std: %s"
							.format(diagnostics.positionRmsError, details),
				)
				// Only bones whose length was actually constrained by the measurements can be poorly
				// determined; an unconstrained bone (e.g. the upper arm when the forearm is not
				// tracked) simply stays at its prior and is not a fit problem.
				val uncertain = AutoBone.ADJUSTABLE_BONES.filter {
					it in diagnostics.constrainedBones && (diagnostics.posteriorStd[it] ?: 0f) > POORLY_DETERMINED_STD
				}
				if (uncertain.isNotEmpty()) {
					AppLogger.skeleton.warn(
						"[AutoBone] Poorly determined bones (posterior std > ${POORLY_DETERMINED_STD * 100f} cm): ${uncertain.joinToString { it.name }}",
					)
				}
			}
			true
		} catch (e: Exception) {
			AppLogger.skeleton.error(e, "[AutoBone] Failed to fit proportions")
			false
		}

		receiver.sendRpc(
			AutoBoneProcessStatusResponse(
				processType = AutoBoneProcessType.PROCESS,
				current = frames.size.toUInt(),
				total = frames.size.toUInt(),
				completed = true,
				success = success,
				eta = 0f,
			),
		)
	}

	private fun applyResult(receiver: SolarXRBridge) {
		val result = lastResult ?: return
		val diagnostics = result.diagnostics
		val current = userConfig.context.state.value.data
		val currentLengths = configToBoneValues(current.proportions)

		// Keep the user's current value for any bone the fit could not determine (untouched by the
		// measurements, or too uncertain): applying a value that is really just the prior (or a
		// noisy guess) would silently overwrite their calibrated proportions.
		val proportionsToApply = HashMap<String, Float>()
		val skipped = ArrayList<SkeletonBone>()
		for ((name, value) in result.proportions) {
			val bone = SkeletonBone.valueOf(name)
			val constrained = diagnostics?.constrainedBones?.contains(bone) ?: true
			val std = diagnostics?.posteriorStd?.get(bone) ?: 0f
			if (diagnostics != null && (!constrained || std > POORLY_DETERMINED_STD)) {
				skipped.add(bone)
			} else {
				proportionsToApply[name] = value
			}
		}
		if (skipped.isNotEmpty()) {
			val names = skipped.joinToString { it.name }
			receiver.context.scope.launch {
				AppLogger.skeleton.warn("[AutoBone] Keeping current proportions for poorly determined bones: $names")
			}
		}

		val mergedLengths = result.lengths.toMutableMap()
		for (bone in skipped) {
			currentLengths[bone]?.let { mergedLengths[bone] = it }
		}
		val appliedHeight = mergedLengths.height()
		userConfig.context.dispatch(
			UserConfigActions.Update {
				copy(
					userHeight = appliedHeight,
					proportions = proportions + proportionsToApply,
				)
			},
		)
		reportProportionsMethodUsage(errorReporting, "autobone")
	}

	private fun epochResponse(
		epoch: Int,
		total: Int,
		error: Float,
		lengths: Map<SkeletonBone, Float>,
	): AutoBoneEpochResponse = AutoBoneEpochResponse(
		currentEpoch = epoch.toUInt(),
		totalEpochs = total.toUInt(),
		epochError = error,
		adjustedSkeletonParts = AutoBone.ADJUSTABLE_BONES.map { bone ->
			val spec = BONE_SPECS.getValue(bone)
			SkeletonPart(
				bone = bone,
				value = lengths.getValue(bone),
				minValue = spec.min,
				maxValue = spec.max,
			)
		},
	)

	companion object {
		private const val PROGRESS_STEP = 5
		private const val POORLY_DETERMINED_STD = 0.02f
	}
}
