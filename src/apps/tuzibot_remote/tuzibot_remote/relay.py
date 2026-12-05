"""单车调试中转服务。遥控许可仅驻留在当前服务实例。"""
import hmac
import json
import os
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from secrets import token_urlsafe
from time import monotonic, time

from .ble_control import bluetooth_credential

LEASE = 0.65
READY_AGE = 0.85
ONLINE_AGE = 2.0
PAIR_AGE = 900
PAIR_PREFIX = 'tuzibot-pair-v1:'
DIRECTIONS = ('forward', 'reverse', 'left', 'right')


class RequestError(ValueError):
    def __init__(self, status, message):
        super().__init__(message)
        self.status = status


class Relay:
    def __init__(self):
        self.lock = threading.Lock()
        self.seen = -float('inf')
        self.device = None
        self.ready = False
        self.state = {}
        self.permit = None
        self.hold = None
        self.jobs = {}
        self.pair_ticket = None

    def issue_pairing(self):
        with self.lock:
            code = PAIR_PREFIX + token_urlsafe(24)
            self.pair_ticket = (code, monotonic() + PAIR_AGE)
            return {'code': code, 'expires_in': PAIR_AGE}

    def redeem_pairing(self, code):
        with self.lock:
            ticket = self.pair_ticket
            if (not ticket or not isinstance(code, str) or len(code) > 90
                    or monotonic() >= ticket[1] or not matches(code, ticket[0])):
                raise RequestError(401, '绑定码已过期或已使用，请扫新的绑定码')
            self.pair_ticket = None

    def expire(self, now):
        if now - self.seen >= READY_AGE or not self.ready:
            self.permit = self.hold = None
        if self.permit and self.permit['until'] <= now:
            self.permit = None
        if self.hold and self.hold['until'] <= now:
            self.hold = None
        for job_id, job in list(self.jobs.items()):
            if job['prune_at'] <= now:
                del self.jobs[job_id]
            elif job['status'] in ('queued', 'working') and job['deadline'] <= now:
                job.update(status='done', result={'ok': False, 'error': '车端处理超时'})

    def tick(self, body, now):
        device = body.get('device')
        if not isinstance(device, str) or not 12 <= len(device) <= 80:
            raise RequestError(400, '设备标识无效')
        if self.device != device:
            if now - self.seen < READY_AGE:
                raise RequestError(409, '已有车端网关在线')
            self.device = device
            self.state = {}
            self.permit = self.hold = None
            self.jobs.clear()
        self.seen = now
        self.ready = body.get('drive_ready') is True
        if not self.ready:
            self.permit = self.hold = None
        state = body.get('state')
        if isinstance(state, dict):
            self.state = state
        command = None
        if self.hold:
            command = {
                'hold': self.hold['id'],
                'direction': self.hold['direction'],
                'remaining_ms': int(max(0, self.hold['until'] - now) * 1000),
            }
        return {'command': command}

    def drive(self, op, body, now):
        hold_id = body.get('hold')
        if op == 'stop':
            for field in ('permit', 'hold'):
                item = getattr(self, field)
                if item and (hold_id == item['id'] or hold_id is None):
                    setattr(self, field, None)
            return {'ok': True}
        if not self.ready or now - self.seen >= READY_AGE:
            raise RequestError(409, '车端遥控未就绪')
        if op == 'arm':
            if self.hold:
                raise RequestError(409, '已有一次遥控正在运行')
            direction = body.get('direction')
            if direction not in DIRECTIONS:
                raise RequestError(400, '方向无效')
            self.permit = {'id': token_urlsafe(18), 'until': now + 0.8, 'direction': direction}
            return {'hold': self.permit['id']}
        if op == 'start' and self.permit and self.permit['id'] == hold_id:
            self.hold = dict(self.permit, until=now + LEASE)
            self.permit = None
        elif op == 'keep' and self.hold and self.hold['id'] == hold_id:
            self.hold['until'] = now + LEASE
        else:
            raise RequestError(409, '遥控已结束，请松手后重新按住')
        return {'ok': True}

    def add_job(self, body, now):
        if now - self.seen >= ONLINE_AGE:
            raise RequestError(409, '车辆离线')
        kind = body.get('kind')
        if kind == 'snapshot':
            if body.get('camera') not in ('front', 'rear', 'guide'):
                raise RequestError(400, '未知相机')
        elif kind != 'plan' or not isinstance(body.get('request'), dict):
            raise RequestError(400, '任务参数无效')
        if sum(job['status'] != 'done' for job in self.jobs.values()) >= 2 or len(self.jobs) >= 60:
            raise RequestError(429, '试验请求过多，请稍后重试')
        job_id = token_urlsafe(12)
        self.jobs[job_id] = {
            'id': job_id, 'payload': body, 'status': 'queued', 'deadline': now + 8, 'prune_at': now + 60,
        }
        return {'id': job_id}

    def exchange_jobs(self, body, now):
        if body.get('device') != self.device or now - self.seen >= ONLINE_AGE:
            return {'job': None}
        result = body.get('result')
        if isinstance(result, dict) and isinstance(result.get('id'), str):
            job = self.jobs.get(result['id'])
            if job and job['status'] == 'working' and isinstance(result.get('data'), dict):
                job.update(status='done', result=result['data'])
        for job in self.jobs.values():
            if job['status'] == 'queued':
                job['status'] = 'working'
                return {'job': {'id': job['id'], **job['payload']}}
        return {'job': None}

    def handle(self, path, method, body):
        with self.lock:
            now = monotonic()
            self.expire(now)
            if path == '/v1/state' and method == 'GET':
                age = now - self.seen
                return {
                    'online': age < ONLINE_AGE,
                    'age_ms': int(age * 1000) if self.device else None,
                    'drive_ready': self.ready and age < READY_AGE,
                    'driving': bool(self.hold),
                    'state': self.state,
                    'server_time': time(),
                }
            if path == '/v1/device/tick' and method == 'POST':
                return self.tick(body, now)
            if path == '/v1/device/jobs' and method == 'POST':
                return self.exchange_jobs(body, now)
            drive_ops = ('arm', 'start', 'keep', 'stop')
            if path in ('/v1/drive/' + op for op in drive_ops) and method == 'POST':
                return self.drive(path.rsplit('/', 1)[1], body, now)
            if path == '/v1/jobs' and method == 'POST':
                return self.add_job(body, now)
            if path.startswith('/v1/jobs/') and method == 'GET':
                job = self.jobs.get(path.rsplit('/', 1)[1])
                if not job:
                    raise RequestError(404, '试验结果已过期')
                return {'status': job['status'], 'result': job.get('result')}
            raise RequestError(404, '接口不存在')


def matches(value, expected):
    return hmac.compare_digest(value.encode(), expected.encode())


def operator_signature(nonce, operator_key):
    return hmac.digest(operator_key.encode(), f'tuzibot-phone-v1:{nonce}'.encode(), 'sha256').hex()


def phone_token(operator_key):
    nonce = token_urlsafe(24)
    return f'p1.{nonce}.{operator_signature(nonce, operator_key)}'


def valid_operator(supplied, operator_key):
    if matches(supplied, operator_key):
        return True
    parts = supplied.split('.')
    return (len(parts) == 3 and parts[0] == 'p1' and len(parts[1]) == 32
            and matches(parts[2], operator_signature(parts[1], operator_key)))


def make_server(address, device_key, operator_key):
    if min(len(device_key), len(operator_key)) < 24 or device_key == operator_key:
        raise ValueError('车端密钥和操作密钥须不同，各至少 24 个字符')
    relay = Relay()

    class Handler(BaseHTTPRequestHandler):
        timeout = 3

        def log_message(self, *_):
            # 心跳频繁，且请求内容可能包含凭据。
            pass

        def reply(self, status, data):
            raw = json.dumps(data, ensure_ascii=False, allow_nan=False).encode()
            self.send_response(status)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.send_header('Content-Length', str(len(raw)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(raw)

        def handle_request(self):
            if self.path == '/health' and self.command == 'GET':
                self.reply(200, {'ok': True})
                return
            try:
                if self.path in ('/v1/pair/issue', '/v1/pair/exchange'):
                    if self.command != 'POST':
                        raise RequestError(404, '接口不存在')
                    if self.path.endswith('/issue'):
                        if not matches(self.headers.get('X-Tuzibot-Operator', ''), operator_key):
                            raise RequestError(401, '身份校验失败')
                        self.reply(200, relay.issue_pairing())
                    else:
                        relay.redeem_pairing(self.read_body().get('code'))
                        self.reply(200, {
                            'operator_token': phone_token(operator_key),
                            'ble_credential': bluetooth_credential(device_key),
                        })
                    return

                is_device = self.path.startswith('/v1/device/')
                if is_device:
                    authorized = matches(self.headers.get('X-Tuzibot-Device', ''), device_key)
                else:
                    authorized = valid_operator(self.headers.get('X-Tuzibot-Operator', ''), operator_key)
                if not authorized:
                    raise RequestError(401, '身份校验失败')
                if self.path == '/v1/ble/credential' and self.command == 'POST':
                    self.reply(200, bluetooth_credential(device_key))
                    return
                body = self.read_body() if self.command == 'POST' else {}
                self.reply(200, relay.handle(self.path, self.command, body))
            except RequestError as error:
                self.reply(error.status, {'error': str(error)})
            except (ValueError, UnicodeError):
                self.reply(400, {'error': '请求格式无效'})
            except (BrokenPipeError, ConnectionResetError, TimeoutError):
                pass

        def read_body(self):
            size = int(self.headers.get('Content-Length', '0'))
            if not 0 < size <= 768_000:
                raise RequestError(413, '请求正文超出限制')
            body = json.loads(self.rfile.read(size))
            if not isinstance(body, dict):
                raise ValueError('必须提交 JSON 对象')
            return body

        do_GET = do_POST = handle_request

    return ThreadingHTTPServer(address, Handler)


def main():
    address = (os.getenv('TUZIBOT_LISTEN', '127.0.0.1'), int(os.getenv('PORT', '8080')))
    with make_server(address, os.getenv('TUZIBOT_DEVICE_KEY', ''), os.getenv('TUZIBOT_OPERATOR_KEY', '')) as server:
        print(f'兔车调试服务监听 {address[0]}:{address[1]}', flush=True)
        server.serve_forever()


if __name__ == '__main__':
    main()
