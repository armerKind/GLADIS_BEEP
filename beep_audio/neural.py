"""Local-only 16 kHz speech/keyword models. No downloads or providers at runtime."""
from __future__ import annotations

from math import isfinite
from pathlib import Path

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


# The first variant is the upstream lexicon entry. The remaining sequences
# cover common short/long A and voiced/unvoiced endings without model training.
KEYWORDS = (('G L AE1 D IH0 S', 'GLADYS'), ('G L AE1 D IH0 Z', 'GLADYS'),
            ('G L AA1 D IH0 S', 'GLADIS'), ('G L AA1 D IH0 Z', 'GLADIS'),
            ('G L AA1 D IY0 S', 'GLADIS'))


class SherpaWake:
    """CPU streaming open-vocabulary keyword spotter; only the named aliases qualify."""

    def __init__(self, model_dir, keywords_file):
        import numpy as np
        import sherpa_onnx

        self.np = np
        root = Path(model_dir)
        self.backend = sherpa_onnx.KeywordSpotter(
            tokens=str(root / 'tokens.txt'),
            encoder=str(root / 'encoder-epoch-13-avg-2-chunk-8-left-64.int8.onnx'),
            decoder=str(root / 'decoder-epoch-13-avg-2-chunk-8-left-64.onnx'),
            joiner=str(root / 'joiner-epoch-13-avg-2-chunk-8-left-64.int8.onnx'),
            num_threads=1, provider='cpu', num_trailing_blanks=1,
            keywords_score=2.0, keywords_threshold=.25, keywords_file=str(keywords_file))
        self.reset()

    def reset(self):
        self.stream = self.backend.create_stream()

    def feed(self, pcm):
        samples = self.np.frombuffer(pcm, dtype='<i2').astype('float32') / 32768
        self.stream.accept_waveform(16000, samples)
        for _ in range(32):  # Bounded overload protection, including final silence padding.
            if not self.backend.is_ready(self.stream):
                return False
            self.backend.decode_stream(self.stream)
            if self.backend.get_result(self.stream).strip().upper() in {'GLADIS', 'GLADYS'}:
                return True
        raise AudioContractError('keyword decoder exceeded its work budget')


def load_neural(model_dir, keywords_file):
    root = Path(model_dir)
    files = ('silero_vad.onnx', 'tokens.txt', 'encoder-epoch-13-avg-2-chunk-8-left-64.int8.onnx',
             'decoder-epoch-13-avg-2-chunk-8-left-64.onnx', 'joiner-epoch-13-avg-2-chunk-8-left-64.int8.onnx')
    if not all((root / name).is_file() for name in files):
        raise AudioContractError('local Silero / sherpa model files missing')
    expected = [phones + ' @' + alias for phones, alias in KEYWORDS]
    if Path(keywords_file).read_text(encoding='ascii').splitlines() != expected:
        raise AudioContractError('unexpected wake keyword configuration')
    return SileroVad(SileroOnnx(root / 'silero_vad.onnx')), SherpaWake(root, keywords_file)
