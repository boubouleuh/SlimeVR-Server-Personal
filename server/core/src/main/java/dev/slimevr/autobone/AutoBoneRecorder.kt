package dev.slimevr.autobone

import dev.slimevr.skeleton.BodyPartMap
import dev.slimevr.skeleton.InputSkeleton
import dev.slimevr.skeleton.SkeletonState
import dev.slimevr.skeleton.bodyPartMap
import dev.slimevr.skeleton.inputprocessors.headRootTorsoRotation
import dev.slimevr.skeleton.inputprocessors.neckRootShift
import io.github.axisangles.ktmath.Quaternion
import io.github.axisangles.ktmath.Vector3
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import solarxr_protocol.datatypes.BodyPart

/** A bone input captured during an AutoBone recording. */
data class RecordedBone(
	val rotation: Quaternion,
	val acceleration: Vector3,
	val position: Vector3?,
	val isRotationActive: Boolean,
	val isAccelerationActive: Boolean,
	val isPositionActive: Boolean,
)

/** One sampled frame of the processed skeleton inputs during an AutoBone recording. */
data class AutoBoneFrame(
	val floorLevel: Float,
	val skeletonHeight: Float,
	val bones: BodyPartMap<RecordedBone>,
)

enum class RecordingState { IDLE, RECORDING, COMPLETE, CANCELLED }

data class RecordingStatus(
	val state: RecordingState = RecordingState.IDLE,
	val recordedFrames: Int = 0,
	val totalFrames: Int = 0,
	val etaSeconds: Float = -1f,
)

/**
 * Records the processed skeleton inputs at a fixed rate for [AutoBone] to fit body proportions.
 *
 * [sample] is called from the skeleton tick thread, while the RPC layer reads [status] and calls
 * [startRecording]/[stopRecording]/[cancelRecording] from another thread, so all mutable state is
 * guarded by [lock].
 */
class AutoBoneRecorder(
	val sampleRateMs: Long = DEFAULT_SAMPLE_RATE_MS,
	val sampleCount: Int = DEFAULT_SAMPLE_COUNT,
) {
	private val lock = Any()
	private val frames = ArrayList<AutoBoneFrame>(sampleCount)
	private var lastSampleNanos = Long.MIN_VALUE
	private var recording = false

	private val _status = MutableStateFlow(RecordingStatus(totalFrames = sampleCount))
	val status: StateFlow<RecordingStatus> = _status

	val isRecording: Boolean get() = synchronized(lock) { recording }

	/** Starts a recording, discarding any previous frames. Returns false if already recording. */
	fun startRecording(): Boolean = synchronized(lock) {
		if (recording) return false
		frames.clear()
		lastSampleNanos = Long.MIN_VALUE
		recording = true
		_status.value = RecordingStatus(
			state = RecordingState.RECORDING,
			recordedFrames = 0,
			totalFrames = sampleCount,
			etaSeconds = sampleCount * sampleRateMs / 1000f,
		)
		true
	}

	/** Stops the recording, keeping the frames captured so far. */
	fun stopRecording() = synchronized(lock) {
		if (!recording) return
		recording = false
		_status.value = RecordingStatus(
			state = RecordingState.COMPLETE,
			recordedFrames = frames.size,
			totalFrames = sampleCount,
			etaSeconds = 0f,
		)
	}

	/** Cancels the recording, discarding all captured frames. */
	fun cancelRecording() = synchronized(lock) {
		recording = false
		frames.clear()
		_status.value = RecordingStatus(
			state = RecordingState.CANCELLED,
			recordedFrames = 0,
			totalFrames = sampleCount,
			etaSeconds = -1f,
		)
	}

	/** Returns the captured frames and clears them. Returns null when nothing was recorded. */
	fun takeFrames(): List<AutoBoneFrame>? = synchronized(lock) {
		if (frames.isEmpty()) return null
		val result = ArrayList(frames)
		frames.clear()
		result
	}

	/**
	 * Captures the processed inputs as a frame, rate-limited to one sample every [sampleRateMs].
	 * Does nothing when no recording is running.
	 */
	fun sample(state: SkeletonState, inputs: InputSkeleton, nowNanos: Long) {
		synchronized(lock) {
			if (!recording) return
			if (lastSampleNanos != Long.MIN_VALUE && nowNanos - lastSampleNanos < sampleRateMs * NANOS_PER_MS) return
			lastSampleNanos = nowNanos

			val bones: BodyPartMap<RecordedBone> = bodyPartMap()
			for ((bodyPart, input) in inputs) {
				bones[bodyPart] = RecordedBone(
					rotation = input.rotation,
					acceleration = input.acceleration,
					position = input.position,
					isRotationActive = input.isRotationActive,
					isAccelerationActive = input.isAccelerationActive,
					isPositionActive = input.isPositionActive,
				)
			}
			removeNeckGuess(inputs, bones)
			frames.add(AutoBoneFrame(state.floorLevel, state.skeletonHeight, bones))

			val count = frames.size
			if (count >= sampleCount) {
				recording = false
				_status.value = RecordingStatus(
					state = RecordingState.COMPLETE,
					recordedFrames = count,
					totalFrames = sampleCount,
					etaSeconds = 0f,
				)
			} else {
				_status.value = RecordingStatus(
					state = RecordingState.RECORDING,
					recordedFrames = count,
					totalFrames = sampleCount,
					etaSeconds = (sampleCount - count) * sampleRateMs / 1000f,
				)
			}
		}
	}

	/**
	 * The neck processor moves the head root by an amount that depends on the current neck length,
	 * which is one of the things being fitted. Records the root and the neck as they were before.
	 */
	private fun removeNeckGuess(inputs: InputSkeleton, bones: BodyPartMap<RecordedBone>) {
		val neck = inputs[BodyPart.NECK] ?: return
		if (neck.isRotationActive) return
		val chest = inputs[BodyPart.UPPER_CHEST] ?: return
		val head = bones[BodyPart.HEAD] ?: return
		val position = head.position ?: return
		val torsoRotation = headRootTorsoRotation(inputs) ?: head.rotation
		bones[BodyPart.HEAD] = head.copy(position = position - neckRootShift(torsoRotation, neck.rotation, neck.offset))
		bones[BodyPart.NECK] = bones.getValue(BodyPart.NECK).copy(rotation = chest.rotation)
	}

	companion object {
		const val DEFAULT_SAMPLE_RATE_MS = 20L
		const val DEFAULT_SAMPLE_COUNT = 1500
		private const val NANOS_PER_MS = 1_000_000L
	}
}
