"""Local-only 16 kHz VAD and ASR. No downloads or providers at runtime."""
from __future__ import annotations

from math import isfinite, sqrt
from pathlib import Path
import struct

from .capture import AudioContractError, _pcm


class SileroOnnx:
    """Silero v5 ONNX: 512 new samples, 64 samples context, recurrent state."""

    def __init__(self, path):
        import numpy as np
        import onnxruntime as ort

        self.np = np
        opts = ort.SessionOptions()
        opts.intra_op_num_threads = opts.inter_op_num_threads = 1
        self.session = ort.InferenceSession(str(Path(path)), sess_options=opts,
                                            providers=['CPUExecutionProvider'])
        self.reset()

    def reset(self):
        self.state = self.np.zeros((2, 1, 128), dtype='float32')
        self.context = self.np.zeros((1, 64), dtype='float32')

    def __call__(self, chunk):
        np = self.np
        samples = np.frombuffer(chunk, dtype='<i2').astype('float32')[None, :] / 32768
        joined = np.concatenate((self.context, samples), axis=1)
        out, self.state = self.session.run(None, {'input': joined, 'state': self.state,
                                                  'sr': np.array(16000, dtype='int64')})
        self.context = joined[:, -64:]
        return float(out.item())


class SileroVad:
    """Adapt 20 ms frames to the model's 32 ms inference windows without padding gaps."""

    def __init__(self, scorer, *, onset=.55, offset=.35, onset_windows=2, offset_windows=12):
        if (not 0 < offset < onset < 1 or type(onset_windows) is not int or
                type(offset_windows) is not int or not 1 <= onset_windows <= 8 or
                not 1 <= offset_windows <= 60):
            raise AudioContractError('invalid neural VAD hysteresis')
        self.scorer = scorer
        self.onset, self.offset = onset, offset
        self.onset_windows, self.offset_windows = onset_windows, offset_windows
        self.reset()

    def clear_partial(self):
        self.pending = b''
        self.count = 0
        self.scorer.reset()

    def reset(self):
        self.active = False
        self.clear_partial()

    def abort(self):
        was_active = self.active
        self.reset()
        return was_active

    def observe(self, pcm_s16le):
        if not _pcm(pcm_s16le):
            raise AudioContractError('invalid neural VAD PCM')
        self.pending += pcm_s16le
        if len(self.pending) < 1024:
            return None
        chunk, self.pending = self.pending[:1024], self.pending[1024:]
        prob = self.scorer(chunk)
        if not isfinite(prob) or not 0 <= prob <= 1:
            self.reset()
            raise AudioContractError('invalid neural speech probability')
        qualifying = prob < self.offset if self.active else prob >= self.onset
        self.count = self.count + 1 if qualifying else 0
        if self.count < (self.offset_windows if self.active else self.onset_windows):
            return None
        self.active = not self.active
        self.count = 0
        return 'onset' if self.active else 'end'


WAKE_ASR_SAMPLES = 32000  # At most the opening two seconds (including pre-roll).
_WHISPER_FILES = ('tiny-encoder.int8.onnx', 'tiny-decoder.int8.onnx', 'tiny-tokens.txt')


def normalize_wake_pcm(pcm):
    """Normalize one bounded PCM clip toward -22 dBFS RMS with peak headroom."""
    if not isinstance(pcm, bytes) or not 0 < len(pcm) <= WAKE_ASR_SAMPLES * 2 or len(pcm) % 2:
        raise AudioContractError('invalid wake ASR PCM')
    fmt = f'<{len(pcm) // 2}h'
    samples = struct.unpack(fmt, pcm)
    peak = max(abs(x) for x in samples)
    if not peak:
        return pcm
    rms = sqrt(sum(x * x for x in samples) / len(samples))
    gain = min(8.0, 2621 / rms, 27852 / peak)
    return struct.pack(fmt, *(round(x * gain) for x in samples))


class WhisperTinyLocal:
    """Unprompted multilingual Whisper tiny; raw audio and text stay in RAM."""

    def __init__(self, model_dir):
        root = Path(model_dir) / 'sherpa-onnx-whisper-tiny'
        if not all((root / name).is_file() for name in _WHISPER_FILES):
            raise AudioContractError('local multilingual Whisper tiny files missing')
        import numpy as np
        import sherpa_onnx

        self.np = np
        encoder, decoder, tokens = (str(root / name) for name in _WHISPER_FILES)
        self.backend = sherpa_onnx.OfflineRecognizer.from_whisper(
            encoder=encoder, decoder=decoder, tokens=tokens, language='', task='transcribe',
            num_threads=2, provider='cpu')  # Default padding preserved the isolated-word control.

    def __call__(self, normalized_pcm):
        samples = self.np.frombuffer(normalized_pcm, dtype='<i2').astype('float32') / 32768
        stream = self.backend.create_stream()
        stream.accept_waveform(16000, samples)
        self.backend.decode_stream(stream)
        return stream.result.text


def load_neural(model_dir):
    root = Path(model_dir)
    if not (root / 'silero_vad.onnx').is_file():
        raise AudioContractError('local Silero model file missing')
    return SileroVad(SileroOnnx(root / 'silero_vad.onnx')), WhisperTinyLocal(root)
