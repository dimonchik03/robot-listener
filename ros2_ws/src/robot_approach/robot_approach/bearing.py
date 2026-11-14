"""Per-request bearing estimators, shared by the live node and the offline replay.

Two modes, one per rung of the comparison ladder
(docs/baseline-comparison-plan.md, A2):

  utterance     - the thesis method: energy-weighted circular mean over the
                  whole phrase, relative energy floor, own-speech and VAD
                  filtering, >= MIN_FRAMES and a concentration test R >= 0.8.
                  It may refuse and ask for a repeat.
  single_frame  - the naive baseline: the last voiced frame of the phrase,
                  taken at face value. It never refuses while any voiced frame
                  exists, which is how a simple "turn to the voice" robot acts.

`window` is a time-ordered list of (frame, gate_ok) pairs, where a frame has
the DoaFrame fields azimuth_rad, speech_energy, device_vad and self_speech, and
gate_ok says whether the stationary gate held when the frame arrived.
"""

from robot_approach.angles import (SIGMA_FLOOR_RAD, bearing_sigma,
                                   weighted_circular_mean, wrap_pi)

BEARING_MODES = ('utterance', 'single_frame')

MIN_FRAMES = 3
MIN_RESULTANT_R = 0.80
# Relative, not absolute: speech_energy units are device- and gain-dependent and
# vary ~10 dB between a speaker at 1 m and at 3 m, so any fixed constant would
# need re-tuning per venue and would not transfer from mock to hardware.
# 0.25 of the in-window peak is -12 dB in power: keeps the voiced frames that
# carry a reliable bearing, drops the low-energy tails that are reverberation.
ENERGY_REL_THRESHOLD = 0.25


def _reject(mode, reason, detail):
    return {'ok': False, 'mode': mode, 'reason': reason, 'detail': detail}


def _accept(mode, azimuth, sigma, n_frames, quality):
    return {'ok': True, 'mode': mode, 'reason': 'accepted', 'detail': '',
            'azimuth': wrap_pi(azimuth), 'sigma': sigma,
            'n_frames': n_frames, 'quality': quality}


def utterance_bearing(window):
    """The thesis estimator; identical to what the live node always did."""
    mode = 'utterance'
    if not window:
        return _reject(mode, 'no_frames', 'empty window')
    moving = sum(1 for _frame, ok in window if not ok)
    frames = [frame for frame, ok in window if ok]
    if not frames:
        # The exact symptom the adversarial review predicted, so it gets its
        # own countable reason rather than hiding inside "too few frames".
        return _reject(mode, 'gate_never_latched', '%d frames, all while moving' % moving)

    peak = max(f.speech_energy for f in frames)
    if peak <= 0.0:
        return _reject(mode, 'silent', 'no speech energy in window')
    floor = ENERGY_REL_THRESHOLD * peak
    kept = [f for f in frames
            if f.device_vad and not f.self_speech and f.speech_energy >= floor]
    if len(kept) < MIN_FRAMES:
        return _reject(mode, 'too_few_frames',
                       '%d < %d after gating' % (len(kept), MIN_FRAMES))

    mean, r, n_eff = weighted_circular_mean([f.azimuth_rad for f in kept],
                                            [f.speech_energy for f in kept])
    if r < MIN_RESULTANT_R:
        # Scattered frames mean reverberation or a competing source, not a
        # speaker: asking for a repeat beats committing to a bad bearing.
        return _reject(mode, 'low_concentration', 'R=%.2f < %.2f' % (r, MIN_RESULTANT_R))
    return _accept(mode, mean, bearing_sigma(r, n_eff), len(kept), r)


def single_frame_bearing(window):
    """Baseline: the last voiced frame, no gate, no floor, no concentration test.

    Own-speech frames are still skipped: even the simplest robot does not
    localize its own loudspeaker, and keeping that filter in both modes means
    the comparison measures aggregation, not echo handling.
    """
    mode = 'single_frame'
    voiced = [frame for frame, _ok in window
              if frame.device_vad and not frame.self_speech and frame.speech_energy > 0.0]
    if not voiced:
        return _reject(mode, 'no_voiced_frame', '%d frames, none voiced' % len(window))
    # One sample has resultant length 1 by definition; the sigma floor is the
    # array's error class, the only honest number a single frame can carry.
    return _accept(mode, voiced[-1].azimuth_rad, SIGMA_FLOOR_RAD, 1, 1.0)


def estimate(mode, window):
    if mode == 'utterance':
        return utterance_bearing(window)
    if mode == 'single_frame':
        return single_frame_bearing(window)
    return _reject(mode, 'unknown_mode', 'bearing_mode must be one of %s' % (BEARING_MODES,))
