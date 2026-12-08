"""Ego-motion Doppler compensation of raw radar frames, before the depth model. No ROS imports.

Why: driving at 0.05 m/s shifts every static return by ~0.6 of the profile's 0.079 m/s Doppler
bin. The bundle's FFTs use no window, so the strong near-floor return, which sits exactly in the
zero-Doppler bin when the robot stands still, leaks into every Doppler bin, and the model draws
that as objects 0.26-0.43 m away (2026-11-16 floor runs; clean at rest and with the wheels
spinning in the air). Removing the robot's own motion from the chirp phases puts static scenery
back at zero Doppler, the case the model handles well.

Model: the beat signal's phase grows with range, phi = 4 pi r / lambda (the same convention that
puts targets at positive range bins). With the radar moving forward at speed v, a static point at
angle theta from the boresight has r(t) = r0 - v cos(theta) t. Multiplying chirp k, sent at time
t_k after the frame's first chirp, by exp(+j 4 pi v t_k / lambda) cancels that exactly straight
ahead (theta = 0) and leaves v (1 - cos theta) elsewhere: for the floor 0.26-0.45 m away (24-47
deg below the boresight) 0.09-0.32 v, i.e. 0.06-0.2 of a Doppler bin at 0.05 m/s. Sideways motion
(turning) is not compensated. `sign` exists so the convention can be checked on recorded data.
"""
import numpy as np


class ChirpTiming:
    """Chirp start times and the carrier wavelength of a radar profile.

    Args:
        n_loops: chirp loops per frame (frame_length).
        n_tx: chirps per loop, one per TX, sent in TX order (time-division MIMO).
        chirp_s: one chirp's period, idle_time + ramp_end_time, in seconds.
        doppler_resolution: m/s per Doppler bin; with n_loops and the loop period it fixes lambda.
    """

    def __init__(self, n_loops, n_tx, chirp_s, doppler_resolution):
        self.n_loops, self.n_tx, self.chirp_s = int(n_loops), int(n_tx), float(chirp_s)
        self.loop_s = self.n_tx * self.chirp_s
        self.wavelength = 2.0 * self.n_loops * self.loop_s * float(doppler_resolution)
        # (loops, tx): when each chirp starts, relative to the first one
        self.times = (np.arange(self.n_loops)[:, None] * self.loop_s
                      + np.arange(self.n_tx)[None, :] * self.chirp_s)

    @classmethod
    def from_profile(cls, profile):
        """From a bundle's radar_profile.json (dict)."""
        x, derived = profile['xwr_config'], profile['derived']
        return cls(n_loops=x['frame_length'], n_tx=derived['raw_frame_shape_int16'][1],
                   chirp_s=(x['idle_time'] + x['ramp_end_time']) * 1e-6,
                   doppler_resolution=derived['doppler_resolution_mps'])

    def bins(self, speed):
        """Doppler bins a static target straight ahead moves by at this speed."""
        return speed * 2.0 * self.n_loops * self.loop_s / self.wavelength


def compensate(iq, speed, timing, sign=1):
    """Remove the Doppler of static scenery straight ahead from a frame recorded while moving.

    Args:
        iq: complex I/Q (loops, tx, rx, samples), e.g. the bundle's iq_from_iiqq(raw frame).
        speed: radar speed along its boresight in m/s (forward positive), from odometry.
        timing: ChirpTiming of the profile the frame was recorded with.
        sign: +1 by the phase convention above; -1 only to test the convention.

    Returns:
        complex64 array of the same shape; unchanged (but copied) for speed 0.
    """
    iq = np.asarray(iq)
    if iq.shape[:2] != timing.times.shape:
        raise ValueError(f'frame {iq.shape} does not match the chirp timing {timing.times.shape}')
    phase = sign * 4.0 * np.pi * float(speed) * timing.times / timing.wavelength
    return (iq * np.exp(1j * phase).astype(np.complex64)[:, :, None, None]).astype(np.complex64)


def range_bin_m(profile):
    """Range FFT bin size of a radar_profile.json, c / (2 * swept bandwidth while sampling)."""
    x = profile['xwr_config']
    bandwidth = x['freq_slope'] * 1e12 * x['adc_samples'] / (x['sample_rate'] * 1e3)
    return 299792458.0 / (2.0 * bandwidth)


def near_doppler_notch(iq, range_bins, attenuation=0.1):
    """Attenuate every non-zero-Doppler bin closer than range_bins range bins; for moving frames only.

    While the robot drives, a few percent of the strong near-range energy (mostly floor 0.5-0.9 m
    away) smears off zero Doppler, and the model draws that as false objects 0.26-0.43 m away.
    Tuned offline on the 36 frames recorded while driving in floor run 5 (2026-11-16): below
    0.91 m at x0.1, frames with > 100 false shortest-step rays went from 36/36 to 0/36 and the
    reflector was tracked to 0.03 m (median). Below 0.65 m it does not work; x0.3 is too weak.
    Applied AT REST it creates false returns (up to 418 rays), so callers apply it only when
    odometry says the robot moves. Exact and invertible bookkeeping: range FFT, Doppler FFT, scale,
    inverse FFTs back to I/Q, so the bundle's own preprocessing still runs unchanged on the result.

    Args:
        iq: complex I/Q (loops, tx, rx, samples).
        range_bins: range FFT bins from 0 m to leave only zero-Doppler energy in.
        attenuation: amplitude factor for the other Doppler bins there (1 = unchanged).
    """
    iq = np.asarray(iq)
    rd = np.fft.fft(np.fft.fft(iq, axis=3), axis=0)
    rd[1:, :, :, :int(range_bins)] *= attenuation
    return np.fft.ifft(np.fft.ifft(rd, axis=0), axis=3).astype(np.complex64)


def speed_at(history, t, max_gap=0.2):
    """Speed from a time-sorted [(stamp s, speed m/s), ...] history nearest to time t.

    None if there is no sample within max_gap seconds (odometry missing or stale).
    """
    if not history:
        return None
    stamps = np.fromiter((s for s, _ in history), dtype=np.float64, count=len(history))
    i = int(np.argmin(np.abs(stamps - t)))
    return history[i][1] if abs(stamps[i] - t) <= max_gap else None
