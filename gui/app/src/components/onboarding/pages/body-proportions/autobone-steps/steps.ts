import { useLocalization } from '@fluent/react';
import { useAtomValue } from 'jotai';
import { BodyPart } from 'solarxr-protocol';
import { assignedTrackersAtom } from '@/store/app-store';

/** Trackers that measure the bend of the torso between the chest and the hip. */
const TORSO_TRACKER_PARTS = [
  BodyPart.LOWER_CHEST,
  BodyPart.UPPER_WAIST,
  BodyPart.LOWER_WAIST,
];

/**
 * The steps shown to the user while recording for AutoBone.
 *
 * Without a tracker on the waist the bend of the torso cannot be measured, so the steps ask for
 * poses that keep the torso straight (upright squats, weight shifts); the fit can then measure the
 * legs and the height without relying on imputed spine rotations.
 */
export function useAutoboneSteps(): string[] {
  const { l10n } = useLocalization();
  const trackers = useAtomValue(assignedTrackersAtom);
  const hasTorsoTracker = trackers.some(({ tracker }) => {
    const part = tracker.info?.bodyPart;
    return part !== undefined && TORSO_TRACKER_PARTS.includes(part);
  });
  const key = hasTorsoTracker
    ? 'onboarding-automatic_proportions-recording-steps'
    : 'onboarding-automatic_proportions-recording-steps-upright';
  return l10n
    .getString(key)
    .split('\n')
    .filter((line) => line.trim().length > 0);
}
