"""A1 true streaming gateway: PCM stream -> FunASR streaming -> JSON.

This gateway does not poll latest.wav. It consumes /audio.pcm from the local
computer and feeds PCM chunks into FunASR streaming inference.
"""
from __future__ import annotations

import argparse
import audioop
import datetime
import json
import logging
import os
import sys
import threading
import time
from pathlib import Path
from typing import Optional

import requests

REPO_ROOT = Path(__file__).resolve().parent.parent
A1_PIPELINE_DIR = REPO_ROOT / "a1_pipeline"
A1_VOICE_DIR = REPO_ROOT / "upstream" / "a1_voice_processing"
sys.path.insert(0, str(A1_VOICE_DIR))
sys.path.insert(0, str(A1_PIPELINE_DIR))

from pipeline import (  # noqa: E402
    DISPATCH_MAP,
    ROBOT_NAME,
    build_response_text,
    map_recipient,
    next_task_id,
)
from worker_manager import Worker, make_conda_cmd  # noqa: E402
from streaming_asr import FunASRStreaming  # noqa: E402
from online_gateway import (  # noqa: E402
    CameraHub,
    MjpegStreamServer,
    TeamDispatcher,
    WebSocketFramePusher,
    build_hand_raise_payload,
    parse_camera_source,
    wait_for_camera_frame,
)


LOGGER = logging.getLogger(__name__)
WORKERS_DIR = A1_PIPELINE_DIR / "workers"
WAKE_SYLLABLE_CHARS = "鹏彭朋蓬澎棚膨硼篷芃砰怦烹嘭碰捧"
WAKE_WORDS = [a + b for a in WAKE_SYLLABLE_CHARS for b in WAKE_SYLLABLE_CHARS]
WAKE_WORDS += ["疼疼", "蹦蹦", "崩崩", "胖胖"]
WAKE_STRIP_CHARS = " \t\r\n,，.。!！?？、:：;；\"'“”‘’"


def now_timestamp() -> str:
    return datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")


def configure_logging(verbose: bool):
    root = logging.getLogger()
    root.handlers.clear()
    handler = logging.StreamHandler()
    handler.setFormatter(logging.Formatter(
        "%(asctime)s [%(levelname)s] %(message)s"))
    root.addHandler(handler)
    root.setLevel(logging.DEBUG if verbose else logging.INFO)


def parse_args():
    parser = argparse.ArgumentParser(description="A1 true streaming gateway")
    parser.add_argument("--camera", default="0")
    parser.add_argument("--audio-stream-url", required=True)
    parser.add_argument("--sample-rate", type=int, default=16000)
    parser.add_argument("--asr-chunk-ms", type=int, default=600)
    parser.add_argument("--speech-rms-threshold", type=float, default=80)
    parser.add_argument("--speech-peak-threshold", type=float, default=300)
    parser.add_argument("--speech-end-silence-ms", type=int, default=700)
    parser.add_argument("--wake-timeout", type=float, default=8.0)
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--public-host", default=None)
    parser.add_argument("--port", type=int, default=18080)
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--fps", type=int, default=20)
    parser.add_argument("--frame-path", default="/tmp/a1_streaming_camera.jpg")
    parser.add_argument("--frame-timeout", type=float, default=10.0)
    parser.add_argument("--a2-endpoint", default=None)
    parser.add_argument("--a2-scp-target", default=None)
    parser.add_argument("--a2-json-path", default="/tmp/a1_latest_task.json")
    parser.add_argument("--a4-endpoint", default=None)
    parser.add_argument("--a4-scp-target", default=None)
    parser.add_argument("--a4-json-path", default="/tmp/a1_latest_a4_task.json")
    parser.add_argument("--a4-text-endpoint", default=None)
    parser.add_argument("--a4-api-key", default="my-secret-key")
    parser.add_argument("--a4-ws-url", default=None)
    parser.add_argument("--a4-ws-fps", type=int, default=10)
    parser.add_argument("--post-timeout", type=float, default=3.0)
    parser.add_argument("--gesture-poll-interval", type=float, default=0.4)
    parser.add_argument("--no-gesture", action="store_true")
    parser.add_argument("--no-reid", action="store_true")
    parser.add_argument("--skip-camera", action="store_true")
    parser.add_argument("--wake-on-recognized-task", action="store_true")
    parser.add_argument("--max-iterations", type=int, default=0)
    parser.add_argument("--profile", action="store_true")
    parser.add_argument("-v", "--verbose", action="store_true")
    return parser.parse_args()


def has_wake(text: str) -> tuple[bool, Optional[str]]:
    normalized = normalize_wake_text(text)
    for word in WAKE_WORDS:
        if word in normalized:
            return True, word
    return False, None


def normalize_wake_text(text: str) -> str:
    return "".join(ch for ch in text if ch not in WAKE_STRIP_CHARS)


def parse_fixed_task(text: str) -> dict:
    resp = {
        "ok": True,
        "asr_text": text,
        "wake_word_detected": has_wake(text)[0],
        "wake_word_hit": has_wake(text)[1],
        "task_type": None,
        "target_object": None,
        "target_person": None,
        "target_scene": None,
        "confidence": 0.0,
    }

    if any(x in text for x in ["喝水", "水杯", "杯子", "茶杯"]):
        resp.update(task_type="fetch_object", target_object="水杯", confidence=0.9)
        return resp
    if any(x in text for x in ["咖啡", "喝咖啡", "喝咖"]):
        resp.update(task_type="fetch_object", target_object="咖啡瓶", confidence=0.9)
        return resp
    if any(x in text for x in ["饼干", "曲奇", "吃饼干", "吃饼"]):
        resp.update(task_type="fetch_object", target_object="饼干盒", confidence=0.9)
        return resp

    if any(x in text for x in ["徐静", "许静", "小徐", "徐老师", "许老师"]):
        person = "徐静"
    elif any(x in text for x in ["唐涛", "小唐", "唐老师"]):
        person = "唐涛"
    else:
        person = None

    if person and "找" in text:
        scene = parse_scene(text)
        resp.update(
            task_type="wait_person",
            target_person=person,
            target_scene=scene,
            confidence=0.9 if scene else 0.75,
        )
    return resp


def parse_scene(text: str) -> Optional[str]:
    rules = [
        ("餐厅", ["餐厅", "饭厅", "吃饭", "用餐", "就餐"]),
        ("卧室", ["卧室", "房间", "床上", "休息", "睡觉", "躺着", "午休", "午睡"]),
        ("卫生间", ["卫生间", "厕所", "洗手间", "洗手", "洗脸", "洗澡", "刷牙", "拿毛巾", "毛巾"]),
        ("办公室", ["办公室", "书房", "看电脑", "用电脑", "办公", "看文件", "整理材料", "材料"]),
        ("阳台", ["阳台", "露台", "收衣服", "晾衣服", "晒太阳", "衣服"]),
    ]
    for scene, aliases in rules:
        if any(alias in text for alias in aliases):
            return scene
    return None


def is_recognized_task(resp: dict) -> bool:
    if resp.get("task_type") == "fetch_object":
        return bool(resp.get("target_object"))
    if resp.get("task_type") == "wait_person":
        return bool(resp.get("target_person") and resp.get("target_scene"))
    return False


def build_final_json(resp: dict, voice_trigger: bool, gesture_trigger: bool,
                     care_recipient_id: Optional[str] = None) -> dict:
    task_type = resp.get("task_type")
    target_object = resp.get("target_object") if task_type == "fetch_object" else None
    target_person = resp.get("target_person") if task_type == "wait_person" else None
    target_scene = resp.get("target_scene") if task_type == "wait_person" else None
    if voice_trigger and gesture_trigger:
        trigger_type = "voice_gesture"
    elif gesture_trigger:
        trigger_type = "gesture"
    else:
        trigger_type = "voice"

    final = {
        "task_id": next_task_id(),
        "timestamp": now_timestamp(),
        "robot_name": ROBOT_NAME,
        "trigger_type": trigger_type,
        "voice_trigger": bool(voice_trigger),
        "gesture_trigger": bool(gesture_trigger),
        "care_recipient_id": care_recipient_id,
        "original_text": resp.get("asr_text", ""),
        "task_type": task_type,
    }
    if target_object:
        final["target_object"] = target_object
    if target_person:
        final["target_person"] = target_person
        final["target_scene"] = target_scene
    final["dispatch_to"] = DISPATCH_MAP.get(task_type, [])
    final["response_text"] = build_response_text(
        task_type, care_recipient_id, target_object, target_person, target_scene)
    return final


class IdentityEventSender:
    """Run ReID in the background and send wake/gesture identity events to A4."""

    def __init__(self, args, camera, frame_path: Path, dispatcher: TeamDispatcher,
                 elder_view_stream_url: str,
                 stream_server: Optional[MjpegStreamServer] = None):
        self.args = args
        self.camera = camera
        self.frame_path = frame_path.with_name(frame_path.stem + "_identity.jpg")
        self.dispatcher = dispatcher
        self.elder_view_stream_url = elder_view_stream_url
        self.stream_server = stream_server
        self.worker: Optional[Worker] = None
        self._lock = threading.Lock()
        self._busy = False
        self._latest_recipient: Optional[str] = None
        self._latest_raw_person: Optional[str] = None

    def start(self):
        if self.args.no_reid or self.camera is None:
            LOGGER.info("ReID identity event sender disabled")
            return
        reid_env = os.environ.get("A1_REID_ENV", os.environ.get("A1_INTENT_ENV", "a1_pipeline"))
        try:
            self.worker = Worker(
                "reid",
                make_conda_cmd(reid_env, str(WORKERS_DIR / "reid_worker.py")),
                ready_timeout=180.0,
            )
            self.worker.start()
        except Exception as exc:
            LOGGER.warning("ReID identity event sender disabled after startup error: %s", exc)
            self.worker = None

    def shutdown(self):
        if self.worker is not None:
            self.worker.shutdown()

    def latest_recipient(self) -> Optional[str]:
        with self._lock:
            return self._latest_recipient

    def latest_identity(self) -> tuple[Optional[str], Optional[str]]:
        with self._lock:
            return self._latest_recipient, self._latest_raw_person

    def wait_recipient(self, timeout: float = 0.8) -> Optional[str]:
        deadline = time.time() + timeout
        while time.time() < deadline:
            with self._lock:
                if self._latest_recipient or not self._busy:
                    return self._latest_recipient
            time.sleep(0.05)
        return self.latest_recipient()

    def notify(self, trigger_type: str, voice_trigger: bool, gesture_trigger: bool,
               original_text: str):
        with self._lock:
            if self._busy:
                return
            self._busy = True
        threading.Thread(
            target=self._send_event,
            args=(trigger_type, voice_trigger, gesture_trigger, original_text),
            daemon=True,
        ).start()

    def _send_event(self, trigger_type: str, voice_trigger: bool, gesture_trigger: bool,
                    original_text: str):
        reid_result = None
        event_t0 = time.perf_counter()
        profile = {}
        try:
            if self.worker is not None and self.camera is not None:
                frame_t0 = time.perf_counter()
                wait_for_camera_frame(self.camera, self.frame_path,
                                      timeout=self.args.frame_timeout)
                profile["identity_frame_sec"] = round(time.perf_counter() - frame_t0, 3)
                reid_t0 = time.perf_counter()
                reid_result = self.worker.call(
                    {"task": "process", "image_path": str(self.frame_path)},
                    timeout=30.0,
                )
                profile["identity_reid_sec"] = round(time.perf_counter() - reid_t0, 3)
            raw_person = (reid_result or {}).get("person_name")
            recipient = map_recipient(raw_person)
            with self._lock:
                self._latest_raw_person = raw_person
                self._latest_recipient = recipient
            if self.stream_server is not None and gesture_trigger:
                self.stream_server.update_a4_hand_identity(recipient, raw_person)

            event_json = {
                "task_id": next_task_id(),
                "timestamp": now_timestamp(),
                "robot_name": ROBOT_NAME,
                "message_type": "wake_event",
                "trigger_type": trigger_type,
                "voice_trigger": bool(voice_trigger),
                "gesture_trigger": bool(gesture_trigger),
                "care_recipient_id": recipient,
                "reid_person_name": raw_person,
                "original_text": original_text,
                "task_type": None,
                "dispatch_to": ["A4"],
                "response_text": f"好的{recipient or '您'}，我在呢，请说。",
            }
            if self.args.profile:
                event_json["_profile_sec"] = {"wake_event": profile}
            dispatch_t0 = time.perf_counter()
            result = self.dispatcher.dispatch(event_json, self.elder_view_stream_url)
            profile["identity_dispatch_sec"] = round(time.perf_counter() - dispatch_t0, 3)
            profile["identity_event_total_sec"] = round(time.perf_counter() - event_t0, 3)
            LOGGER.info("A4 wake identity event sent: %s", json.dumps(
                result, ensure_ascii=False))
            if self.args.profile:
                LOGGER.info("A4 wake identity event profile_sec: %s", json.dumps(
                    profile, ensure_ascii=False))
        except Exception as exc:
            LOGGER.warning("A4 wake identity event failed: %s", exc)
        finally:
            with self._lock:
                self._busy = False


def pcm_level(pcm: bytes) -> tuple[float, float]:
    if not pcm:
        return 0.0, 0.0
    return float(audioop.rms(pcm, 2)), float(audioop.max(pcm, 2))


PROFILE_HIDDEN_KEYS = {
    "trigger_start_sec",
    "wake_check_sec",
    "keyword_parse_sec",
    "recipient_wait_sec",
    "final_json_build_sec",
    "cache_update_sec",
    "trigger_to_output_total_sec",
}


def make_profile_output(profile: dict) -> dict:
    return {
        key: value
        for key, value in profile.items()
        if key not in PROFILE_HIDDEN_KEYS
    }


def start_hand_thread(args, camera, frame_path: Path, event: threading.Event,
                      stop: threading.Event, stream_server: Optional[MjpegStreamServer],
                      elder_view_stream_url: str, latest_frame_url: str,
                      identity_sender: Optional[IdentityEventSender]) -> Optional[Worker]:
    if args.no_gesture or camera is None:
        return None
    yolo_env = os.environ.get("A1_YOLO_ENV", os.environ.get("A1_INTENT_ENV", "a1_pipeline"))
    worker = Worker(
        "yolo_hand",
        make_conda_cmd(yolo_env, str(WORKERS_DIR / "yolo_hand_worker.py")),
        ready_timeout=120.0,
    )
    worker.start()

    def loop():
        while not stop.is_set():
            try:
                wait_for_camera_frame(camera, frame_path, timeout=args.frame_timeout)
                resp = worker.call({"task": "process", "image_path": str(frame_path)}, timeout=5.0)
                if stream_server is not None:
                    recipient, raw_person = (
                        identity_sender.latest_identity()
                        if identity_sender is not None else (None, None)
                    )
                    stream_server.update_a4_hand_payload(
                        build_hand_raise_payload(
                            resp, elder_view_stream_url, latest_frame_url,
                            care_recipient_id=recipient,
                            reid_person_name=raw_person))
                if resp.get("hand_raised"):
                    LOGGER.info("Streaming hand wake detected by %s", resp.get("backend"))
                    event.set()
                time.sleep(args.gesture_poll_interval)
            except Exception as exc:
                LOGGER.warning("Gesture stream check failed: %s", exc)
                time.sleep(1.0)

    threading.Thread(target=loop, daemon=True).start()
    return worker


def main():
    args = parse_args()
    configure_logging(args.verbose)
    public_host = args.public_host or args.host
    elder_view_stream_url = f"http://{public_host}:{args.port}/video.mjpg"
    latest_frame_url = f"http://{public_host}:{args.port}/latest.jpg"
    frame_path = Path(args.frame_path)

    camera = None if args.skip_camera else CameraHub(
        source=parse_camera_source(args.camera),
        width=args.width,
        height=args.height,
        fps=args.fps,
    )
    stream_server = None if camera is None else MjpegStreamServer(camera, args.host, args.port)
    a4_ws_pusher = None if camera is None or not args.a4_ws_url else WebSocketFramePusher(
        camera, args.a4_ws_url, args.a4_ws_fps)
    dispatcher = TeamDispatcher(
        args.a2_endpoint,
        args.a4_endpoint,
        timeout=args.post_timeout,
        a2_scp_target=args.a2_scp_target,
        a2_json_path=args.a2_json_path,
        a4_scp_target=args.a4_scp_target,
        a4_json_path=args.a4_json_path,
        a4_text_endpoint=args.a4_text_endpoint,
        a4_api_key=args.a4_api_key,
    )
    identity_sender = IdentityEventSender(
        args, camera, frame_path, dispatcher, elder_view_stream_url, stream_server)
    stop = threading.Event()
    hand_event = threading.Event()
    hand_worker = None

    try:
        if camera is not None and stream_server is not None:
            camera.start()
            stream_server.start()
            LOGGER.info("A4 elder-view stream: %s", elder_view_stream_url)
            if a4_ws_pusher is not None:
                a4_ws_pusher.start()
        hand_worker = start_hand_thread(
            args, camera, frame_path, hand_event, stop,
            stream_server, elder_view_stream_url, latest_frame_url, identity_sender)
        identity_sender.start()

        asr = FunASRStreaming(sample_rate=args.sample_rate)
        asr.ensure_model()
        chunk_bytes = int(args.sample_rate * args.asr_chunk_ms / 1000) * 2
        silence_bytes = int(args.sample_rate * args.speech_end_silence_ms / 1000) * 2
        LOGGER.info("True streaming listening started: %s", args.audio_stream_url)
        print(
            "\n============================================================\n"
            "  A1 真流式监听已启动：边说边出字，固定关键词命中后立即输出 JSON\n"
            "============================================================",
            flush=True,
        )

        iteration = 0
        audio_buffer = bytearray()
        recent_silence = 0
        voice_trigger = False
        gesture_trigger = False
        segment_text = ""
        last_emit_text = ""
        last_profile = {}
        wake_event_sent = False
        segment_t0: Optional[float] = None

        while True:
            try:
                with requests.get(args.audio_stream_url, stream=True, timeout=(3.0, None)) as resp:
                    resp.raise_for_status()
                    for data in resp.iter_content(chunk_size=4096):
                        if not data:
                            continue
                        audio_buffer.extend(data)
                        if hand_event.is_set():
                            if not gesture_trigger:
                                if segment_t0 is None:
                                    segment_t0 = time.perf_counter()
                                    last_profile = {"trigger_start_sec": 0.0}
                                gesture_trigger = True
                                LOGGER.info("Streaming gesture wake detected")
                                if not wake_event_sent:
                                    identity_sender.notify(
                                        "gesture",
                                        voice_trigger=False,
                                        gesture_trigger=True,
                                        original_text=segment_text,
                                    )
                                    wake_event_sent = True
                            hand_event.clear()
                        while len(audio_buffer) >= chunk_bytes:
                            pcm = bytes(audio_buffer[:chunk_bytes])
                            del audio_buffer[:chunk_bytes]
                            rms, peak = pcm_level(pcm)
                            speech_ok = (
                                rms >= args.speech_rms_threshold
                                or peak >= args.speech_peak_threshold
                            )
                            if speech_ok and segment_t0 is None:
                                segment_t0 = time.perf_counter()
                                last_profile = {"trigger_start_sec": 0.0}
                            if not speech_ok and not voice_trigger and not gesture_trigger:
                                asr.reset()
                                segment_text = ""
                                recent_silence = 0
                                segment_t0 = None
                                continue

                            t0 = time.perf_counter()
                            result = asr.accept_pcm(pcm, is_final=False)
                            asr_sec = time.perf_counter() - t0
                            last_profile["stream_asr_last_sec"] = round(asr_sec, 3)
                            last_profile["stream_asr_total_sec"] = round(
                                float(last_profile.get("stream_asr_total_sec", 0.0)) + asr_sec, 3)
                            last_profile["stream_asr_calls"] = int(
                                last_profile.get("stream_asr_calls", 0)) + 1
                            last_profile["audio_rms"] = round(rms, 1)
                            last_profile["audio_peak"] = round(peak, 1)
                            text = result.text.strip()
                            if text and text != segment_text:
                                segment_text = text
                                LOGGER.info("ASR streaming text: %s", segment_text)

                            wake_t0 = time.perf_counter()
                            wake, wake_hit = has_wake(segment_text)
                            last_profile["wake_check_sec"] = round(
                                time.perf_counter() - wake_t0, 3)
                            if wake:
                                if not voice_trigger:
                                    voice_trigger = True
                                    if segment_t0 is not None:
                                        last_profile["wake_detect_after_sec"] = round(
                                            time.perf_counter() - segment_t0, 3)
                                    LOGGER.info("Streaming wake detected: %s", wake_hit)
                                    if not wake_event_sent:
                                        identity_sender.notify(
                                            "voice_gesture" if gesture_trigger else "voice",
                                            voice_trigger=True,
                                            gesture_trigger=gesture_trigger,
                                            original_text=segment_text,
                                        )
                                        wake_event_sent = True

                            parse_t0 = time.perf_counter()
                            task_resp = parse_fixed_task(segment_text)
                            last_profile["keyword_parse_sec"] = round(
                                time.perf_counter() - parse_t0, 3)
                            if (
                                is_recognized_task(task_resp)
                                and (voice_trigger or gesture_trigger or args.wake_on_recognized_task)
                                and segment_text != last_emit_text
                            ):
                                if args.wake_on_recognized_task:
                                    voice_trigger = True
                                if not wake_event_sent:
                                    identity_sender.notify(
                                        "voice_gesture" if gesture_trigger else "voice",
                                        voice_trigger=voice_trigger,
                                        gesture_trigger=gesture_trigger,
                                        original_text=segment_text,
                                    )
                                    wake_event_sent = True
                                recipient_t0 = time.perf_counter()
                                recipient = identity_sender.wait_recipient()
                                last_profile["recipient_wait_sec"] = round(
                                    time.perf_counter() - recipient_t0, 3)
                                build_t0 = time.perf_counter()
                                final_json = build_final_json(
                                    task_resp,
                                    voice_trigger=voice_trigger,
                                    gesture_trigger=gesture_trigger,
                                    care_recipient_id=recipient,
                                )
                                last_profile["final_json_build_sec"] = round(
                                    time.perf_counter() - build_t0, 3)
                                if args.profile:
                                    final_json["_profile_sec"] = {
                                        "streaming": make_profile_output(last_profile)
                                    }
                                cache_t0 = time.perf_counter()
                                if stream_server is not None and "A2" in final_json.get("dispatch_to", []):
                                    stream_server.update_a2_payload(
                                        TeamDispatcher.build_a2_payload(final_json))
                                if stream_server is not None and "A4" in final_json.get("dispatch_to", []):
                                    stream_server.update_a4_payload(
                                        TeamDispatcher.build_a4_pull_payload(final_json, elder_view_stream_url))
                                last_profile["cache_update_sec"] = round(
                                    time.perf_counter() - cache_t0, 3)
                                dispatch_t0 = time.perf_counter()
                                dispatch_result = dispatcher.dispatch(final_json, elder_view_stream_url)
                                last_profile["dispatch_sec"] = round(time.perf_counter() - dispatch_t0, 3)
                                if segment_t0 is not None:
                                    last_profile["trigger_to_output_total_sec"] = round(
                                        time.perf_counter() - segment_t0, 3)
                                profile_output = make_profile_output(last_profile)
                                if args.profile:
                                    final_json["_profile_sec"] = {"streaming": profile_output}
                                iteration += 1
                                print(json.dumps({
                                    "iteration": iteration,
                                    "final_json": final_json,
                                    "elder_view_stream_url": elder_view_stream_url,
                                    "dispatch_result": dispatch_result,
                                    "profile_sec": profile_output if args.profile else None,
                                }, ensure_ascii=False, indent=2), flush=True)
                                last_emit_text = segment_text
                                asr.reset()
                                segment_text = ""
                                voice_trigger = False
                                gesture_trigger = False
                                recent_silence = 0
                                wake_event_sent = False
                                segment_t0 = None
                                if args.max_iterations and iteration >= args.max_iterations:
                                    return
                                continue

                            if speech_ok:
                                recent_silence = 0
                            else:
                                recent_silence += len(pcm)
                                if recent_silence >= silence_bytes:
                                    final_t0 = time.perf_counter()
                                    final_result = asr.accept_pcm(b"", is_final=True)
                                    final_asr_sec = time.perf_counter() - final_t0
                                    last_profile["stream_asr_final_sec"] = round(final_asr_sec, 3)
                                    last_profile["stream_asr_total_sec"] = round(
                                        float(last_profile.get("stream_asr_total_sec", 0.0)) + final_asr_sec, 3)
                                    final_text = final_result.text.strip()
                                    if final_text and final_text != segment_text:
                                        segment_text = final_text
                                        LOGGER.info("ASR streaming final text: %s", segment_text)

                                    parse_t0 = time.perf_counter()
                                    task_resp = parse_fixed_task(segment_text)
                                    last_profile["keyword_parse_sec"] = round(
                                        time.perf_counter() - parse_t0, 3)
                                    if (
                                        is_recognized_task(task_resp)
                                        and (voice_trigger or gesture_trigger or args.wake_on_recognized_task)
                                        and segment_text != last_emit_text
                                    ):
                                        if args.wake_on_recognized_task:
                                            voice_trigger = True
                                        if not wake_event_sent:
                                            identity_sender.notify(
                                                "voice_gesture" if gesture_trigger else "voice",
                                                voice_trigger=voice_trigger,
                                                gesture_trigger=gesture_trigger,
                                                original_text=segment_text,
                                            )
                                            wake_event_sent = True
                                        recipient_t0 = time.perf_counter()
                                        recipient = identity_sender.wait_recipient()
                                        last_profile["recipient_wait_sec"] = round(
                                            time.perf_counter() - recipient_t0, 3)
                                        build_t0 = time.perf_counter()
                                        final_json = build_final_json(
                                            task_resp,
                                            voice_trigger=voice_trigger,
                                            gesture_trigger=gesture_trigger,
                                            care_recipient_id=recipient,
                                        )
                                        last_profile["final_json_build_sec"] = round(
                                            time.perf_counter() - build_t0, 3)
                                        if args.profile:
                                            final_json["_profile_sec"] = {
                                                "streaming": make_profile_output(last_profile)
                                            }
                                        cache_t0 = time.perf_counter()
                                        if stream_server is not None and "A2" in final_json.get("dispatch_to", []):
                                            stream_server.update_a2_payload(
                                                TeamDispatcher.build_a2_payload(final_json))
                                        if stream_server is not None and "A4" in final_json.get("dispatch_to", []):
                                            stream_server.update_a4_payload(
                                                TeamDispatcher.build_a4_pull_payload(final_json, elder_view_stream_url))
                                        last_profile["cache_update_sec"] = round(
                                            time.perf_counter() - cache_t0, 3)
                                        dispatch_t0 = time.perf_counter()
                                        dispatch_result = dispatcher.dispatch(
                                            final_json, elder_view_stream_url)
                                        last_profile["dispatch_sec"] = round(
                                            time.perf_counter() - dispatch_t0, 3)
                                        if segment_t0 is not None:
                                            last_profile["trigger_to_output_total_sec"] = round(
                                                time.perf_counter() - segment_t0, 3)
                                        profile_output = make_profile_output(last_profile)
                                        if args.profile:
                                            final_json["_profile_sec"] = {"streaming": profile_output}
                                        iteration += 1
                                        print(json.dumps({
                                            "iteration": iteration,
                                            "final_json": final_json,
                                            "elder_view_stream_url": elder_view_stream_url,
                                            "dispatch_result": dispatch_result,
                                            "profile_sec": profile_output if args.profile else None,
                                        }, ensure_ascii=False, indent=2), flush=True)
                                        last_emit_text = segment_text
                                        if args.max_iterations and iteration >= args.max_iterations:
                                            return
                                    asr.reset()
                                    segment_text = ""
                                    voice_trigger = False
                                    gesture_trigger = False
                                    recent_silence = 0
                                    wake_event_sent = False
                                    segment_t0 = None
            except requests.RequestException as exc:
                LOGGER.warning("Audio stream reconnect after error: %s", exc)
                time.sleep(1.0)
    finally:
        stop.set()
        if hand_worker is not None:
            hand_worker.shutdown()
        identity_sender.shutdown()
        if stream_server is not None:
            stream_server.stop()
        if a4_ws_pusher is not None:
            a4_ws_pusher.stop()
        if camera is not None:
            camera.stop()


if __name__ == "__main__":
    main()
