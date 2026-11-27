"""Explicitly started K230 observation service. This module never drives motors.

The controller selects one perception mode at a time. DRIVE sends field features (K frames),
the task modes send observations (V frames), IDLE captures nothing.
"""
import gc
import json
import time

from app.link.protocol import PROTOCOL_VERSION
from app.perception.common import observation

TASK_MODES = ('QR', 'COLOR', 'RING', 'TOP')
EMPTY_FEATURE_INTERVAL_MS = 500
MAX_FEATURE_AGE_MS = 250
MAX_TASK_AGE_MS = 175


def _clock_ms():
    return time.ticks_ms() if hasattr(time, 'ticks_ms') else int(time.monotonic()*1000)


def _elapsed(now, before):
    return time.ticks_diff(now, before) if hasattr(time, 'ticks_diff') else now-before


def _setting(config, key, default=None):
    return config.get(key, default) if isinstance(config, dict) else getattr(config, key, default)


def run_loop(camera, vision, uart, config, clock_ms=None, exitpoint=None,
             sleep_ms=None, emit=None, max_iterations=None, features=None, display=None,
             annotate_preview=None, preview_features=None, profile=None):
    """Inject adapters for host tests; only main() constructs physical hardware.

    features: object with camera_id and observe(frame) -> (points, edges) or None; enables DRIVE.
    display: callable receiving the newest mission snapshot (decoded M frame).
    annotate_preview: draw the task observation onto its source frame before preview.
    preview_features: render the current DRIVE observation after the send decision.
    profile: optional callback receiving stage, elapsed milliseconds.
    A supplied vision service with close() is released on exit.
    """
    clock_ms=clock_ms or _clock_ms
    exitpoint=exitpoint or (lambda: None)
    sleep_ms=sleep_ms or (lambda ms: time.sleep(ms/1000))
    emit=emit or (lambda value: print(json.dumps(value)))
    modes=TASK_MODES+(('DRIVE',) if features is not None else ())
    mode=_setting(config,'DEFAULT_MODE','QR')
    if mode not in modes+('IDLE',):
        raise ValueError('Unsupported default mode')
    target_id=_setting(config,'DEFAULT_TARGET_ID')
    station=_setting(config,'DEFAULT_STATION')
    config_id=_setting(config,'CONFIG_ID')
    iterations=frames=detect_total=send_accepted=feature_frames=0
    last_emit=last_feature_tx=shown=None
    consecutive_errors=0
    uart_unsent_bytes=0
    display_tick_failed=False
    started=clock_ms()
    stopped='ITERATION_LIMIT'
    get_task_frame = getattr(camera, "get_task_frame", None)
    try:
        if hasattr(features, 'start'):
            features.start()
        camera.start()
        emit({'event':'START','mode':mode,'motors_enabled':False,
              'uart_enabled':getattr(uart,'enabled',False),
              'uart_reason':getattr(uart,'reason','UNKNOWN'),
              'features':features is not None,
              'camera_ids':list(_setting(config,'CAMERA_IDS',(2,)))})
        while max_iterations is None or iterations<max_iterations:
            exitpoint()
            iterations+=1
            stop=False
            for command in uart.poll():
                seq=command['seq']
                action=command['command']
                if action=='STOP':
                    uart.send_ack(seq,'STOPPED','OBSERVATION_SERVICE_STOPPED')
                    stopped='CONTROL_STOP'
                    stop=True
                    break
                if action=='HELLO':
                    if command['protocol']!=PROTOCOL_VERSION:
                        uart.send_ack(seq,'ERROR','PROTO_MISMATCH')
                    elif config_id is not None and command['config_id']!=config_id:
                        uart.send_ack(seq,'ERROR','CONFIG_MISMATCH')
                    else:
                        uart.send_ack(seq,'ACK','HELLO_OK')
                elif action=='PING':
                    uart.send_ack(seq,'PONG','OBSERVATION_ONLY')
                elif action=='MODE':
                    requested=command.get('mode')
                    if requested not in modes+('IDLE',):
                        uart.send_ack(seq,'ERROR','UNSUPPORTED_MODE')
                        continue
                    mode=requested
                    target_id=command.get('target_id')
                    station=command.get('station')
                    last_feature_tx=None
                    # Restart a bounded scan while preserving QR task de-duplication.
                    if hasattr(vision,'tracker'):
                        vision.tracker.reset()
                    if hasattr(vision,'qr'):
                        vision.qr.reset_scan()
                    uart.send_ack(seq,'ACK','MODE_SET')
                else:
                    uart.send_ack(seq,'ERROR','UNSUPPORTED_CONTROL')
            if stop:
                break
            uart.heartbeat(clock_ms())
            status=getattr(uart,'status',None)
            if display is not None:
                if status is not None and status is not shown:
                    shown=status
                    try:
                        if hasattr(display,'on_status'):
                            display.on_status(status)
                        else:
                            display(status)
                    except Exception as error:
                        emit({'event':'DISPLAY_ERROR','reason':str(error)})
                tick=getattr(display,'tick',None)
                if tick is not None:
                    try:
                        tick()
                        display_tick_failed=False
                    except Exception as error:
                        if not display_tick_failed:
                            emit({'event':'DISPLAY_ERROR','reason':str(error)})
                        display_tick_failed=True
            if mode=='IDLE':
                sleep_ms(5)
                continue
            if mode=='DRIVE':
                try:
                    frame=camera.get_frame(features.camera_id)
                    if profile is not None:
                        detect_started = clock_ms()
                    found=features.observe(frame)
                    now=clock_ms()
                    if profile is not None:
                        profile("detector", _elapsed(now, detect_started))
                    if found is not None:
                        points,edges=found
                        age=_elapsed(now,frame['timestamp_ms'])
                        due=last_feature_tx is None or _elapsed(now,last_feature_tx)>=EMPTY_FEATURE_INTERVAL_MS
                        if (0<=age<=MAX_FEATURE_AGE_MS and (points or edges or due)
                                and uart.send_features(frame['frame_id'],age,points,edges)):
                            feature_frames+=1
                            last_feature_tx=now
                        if profile is not None:
                            profile("observation_age", age)
                except (ValueError,RuntimeError,AttributeError,ImportError,OSError) as error:
                    emit({'event':'FEATURES_UNAVAILABLE','reason':str(error)})
                else:
                    if found is not None and preview_features is not None:
                        try:
                            preview_features(frame, found)
                        except Exception as error:
                            emit({'event':'PREVIEW_ERROR','reason':str(error)})
                sleep_ms(_setting(config,'LOOP_YIELD_MS',2))
                continue
            before=clock_ms()
            frame=None
            try:
                frame = (get_task_frame(mode) if get_task_frame is not None else
                         camera.get_frame(camera.camera_for_mode(mode)))
                if profile is not None:
                    detect_started = clock_ms()
                result=vision.detect(mode,frame,target_id=target_id,station=station)
                if profile is not None:
                    detected_at = clock_ms()
                    profile("detector", _elapsed(detected_at, detect_started))
                    if frame is not None:
                        profile("observation_age", _elapsed(detected_at, frame["timestamp_ms"]))
                result.setdefault('target_pose_valid',False)
                if (result["status"] == "OK" and getattr(vision, "wire_pixels", False) and
                        not 0 <= _elapsed(clock_ms(), frame["timestamp_ms"]) <= MAX_TASK_AGE_MS):
                    vision.tracker.reset()
                    vision.qr.reset_scan()
                    result = observation(mode, frame, target_id, station, "UNAVAILABLE", "STALE_TASK_FRAME")
                consecutive_errors=0
            except Exception as error:
                result=observation(mode,None,target_id,station)
                result.update(status='ERROR',reason='CAPTURE_ERROR: '+str(error),target_pose_valid=False)
                consecutive_errors+=1
            # The wire names the camera by role; the controller does not know device numbers.
            if result.get('camera_id') is not None:
                result['camera_id']='QR' if mode=='QR' else 'ARM'
            detect_total+=max(0,_elapsed(clock_ms(),before))
            frames+=1
            try:
                if uart.send_observation(result):
                    send_accepted+=1
            except (ValueError,TypeError) as error:
                # A malformed observation cannot terminate stop/heartbeat handling.
                emit({'event':'SERIAL_ENCODE_ERROR','reason':str(error),'motors_enabled':False})
            if frame is not None and hasattr(camera, 'show_frame'):
                if annotate_preview is not None:
                    try:
                        annotate_preview(frame, result, target_id)
                    except Exception as error:
                        emit({'event':'PREVIEW_ERROR','reason':str(error)})
                try:
                    camera.show_frame(frame)
                except Exception as error:
                    emit({'event':'PREVIEW_ERROR','reason':str(error)})
            now=clock_ms()
            if last_emit is None or _elapsed(now,last_emit)>=_setting(config,'REPORT_INTERVAL_MS',1000):
                emit({'event':'OBSERVATION','observation':result,'motors_enabled':False})
                last_emit=now
                gc.collect()
            if consecutive_errors>=_setting(config,'MAX_CAPTURE_ERRORS',3):
                mode='IDLE'
                emit({'event':'CAPTURE_UNAVAILABLE','action':'IDLE','motors_enabled':False})
            sleep_ms(_setting(config,'LOOP_YIELD_MS',2))
    finally:
        try:
            try:
                try:
                    if hasattr(features, 'close'):
                        features.close()
                finally:
                    if hasattr(vision, 'close'):
                        vision.close()
            finally:
                camera.close()
        finally:
            try:
                if hasattr(uart,'drain'):
                    uart.drain(max_writes=16)
                uart_unsent_bytes=len(getattr(uart,'tx_buffer',b''))
            finally:
                uart.close()
    metrics={'event':'STOP','reason':stopped,'iterations':iterations,'frames':frames,
             'mean_processing_ms':detect_total/frames if frames else None,
             'elapsed_ms':_elapsed(clock_ms(),started),'uart_queued_observations':send_accepted,
             'uart_unsent_bytes_on_close':uart_unsent_bytes,'feature_frames':feature_frames,
             'motors_enabled':False,'heap_free_bytes':gc.mem_free() if hasattr(gc,'mem_free') else None,
             'camera_cleanup_errors':getattr(camera,'close_errors',[])}
    emit(metrics)
    return metrics
