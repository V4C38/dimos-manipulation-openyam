"""Bounded draft-only dictation using dimOS's installed audio pipeline."""

from __future__ import annotations

import asyncio
from collections.abc import Callable
from importlib import import_module
from importlib.util import find_spec

import numpy as np
from numpy.typing import NDArray

from dimos.ar.async_execution import BoundedWorker

SPEECH_MAX_BYTES = 2_097_152
SPEECH_MIME_TYPES = {"audio/webm", "audio/ogg", "audio/mp4", "audio/wav"}


def validate_recording(request_id: object, mime_type: object, size: object) -> tuple[str, str]:
    if not isinstance(request_id, str) or not 1 <= len(request_id) <= 128:
        raise ValueError("invalid transcription request id")
    if (not isinstance(mime_type, str) or len(mime_type) > 128
            or mime_type.split(";", 1)[0] not in SPEECH_MIME_TYPES):
        raise ValueError("unsupported recording format")
    if type(size) is not int or not 6 <= size <= SPEECH_MAX_BYTES:
        raise ValueError("recording exceeds the 2 MiB limit")
    return request_id, mime_type


def _load_cpu_recognizer() -> Callable[[NDArray[np.float32]], str]:
    try:
        whisper = import_module("whisper")
    except ImportError:
        faster_whisper = import_module("faster_whisper")
        model = faster_whisper.WhisperModel("base", device="cpu", compute_type="int8")

        def recognize(samples: NDArray[np.float32]) -> str:
            segments, _ = model.transcribe(samples, language="en")
            return " ".join(segment.text.strip() for segment in segments)

        return recognize

    whisper_model = whisper.load_model("base", device="cpu")

    def recognize_openai(samples: NDArray[np.float32]) -> str:
        transcript = whisper_model.transcribe(samples, language="en", fp16=False)["text"]
        if not isinstance(transcript, str):
            raise TypeError("Whisper returned an invalid transcript")
        return transcript

    return recognize_openai


class LocalSpeechTranscriber:
    """One lazy model, one native operation, no audio or transcript history."""

    def __init__(self, transcribe: Callable[[bytes], str] | None = None) -> None:
        self._worker = BoundedWorker("ar-dictation")
        self._transcribe = transcribe
        self._recognize: Callable[[NDArray[np.float32]], str] | None = None

    def availability_error(self) -> str | None:
        if self._transcribe is not None:
            return None
        if find_spec("av") is None:
            return "Local dictation audio dependencies are missing. Reinstall dimos-ar in the selected dimOS environment, then reconnect."
        if find_spec("faster_whisper") is None and find_spec("whisper") is None:
            return "Local dictation needs dimos-ar[speech] in the selected dimOS environment. Install the speech extra, then reconnect."
        return None

    def _local_transcribe(self, recording: bytes, progress: Callable[[str], None]) -> str:
        # Reuse VoiceInput audio preparation, with CPU inference whose errors
        # reach the dictation request instead of becoming an empty transcript.
        import reactivex as rx

        from dimos.stream.audio.decode import decode_audio_bytes
        from dimos.stream.audio.node_normalizer import AudioNormalizer

        audio = decode_audio_bytes(recording)
        if audio is None:
            raise ValueError("The recording could not be decoded. Try recording again.")
        if len(audio.data) > audio.sample_rate * 30:
            raise ValueError("Recordings must be shorter than 30 seconds.")
        try:
            if self._recognize is None:
                progress("preparing")
                self._recognize = _load_cpu_recognizer()
            progress("transcribing")
            normalized = AudioNormalizer().consume_audio(rx.just(audio)).emit_audio().run()
            result = self._recognize(normalized.data.flatten()).strip()
        except Exception as exc:
            # The WebSocket endpoint sends this message to the requesting client.
            raise RuntimeError("The local speech backend failed. Try recording again.") from exc
        if not result:
            raise ValueError("No speech was heard. Try recording again.")
        return result[:2000]

    async def transcribe(
        self, recording: bytes, progress: Callable[[str], None] = lambda _status: None
    ) -> str:
        if not 6 <= len(recording) <= SPEECH_MAX_BYTES:
            raise ValueError("recording exceeds the 2 MiB limit")
        loop = asyncio.get_running_loop()

        def notify(status: str) -> None:
            if not loop.is_closed():
                loop.call_soon_threadsafe(progress, status)

        def work() -> str:
            if self._transcribe is not None:
                return self._transcribe(recording)
            return self._local_transcribe(recording, notify)

        # Loading the installed model (including its normal first-use cache
        # preparation) has a separate, longer allowance than transcription.
        timeout = 180 if self._recognize is None and self._transcribe is None else 45
        async with asyncio.timeout(timeout):
            result = await self._worker.run_if_idle(work)
        if result is None:
            raise RuntimeError("Dictation is busy. Try recording again shortly.")
        return result[:2000]

    def close(self) -> None:
        self._worker.close()
