"""Read-only servo telemetry, using this duck's measured joint mapping.

The UART reader permits only one fixed Protocol 2 READ, never a control write.
ServoCapture is used under the parent Capture's lock; it never starts a source.
"""
from collections import deque
import csv
from datetime import datetime, timezone
import math
import os
import select
import struct
import time

JOINT_IDS = (10, 11, 23, 22, 14, 34, 33, 31, 32, 30, 20, 21, 13, 12, 24)
JOINT_NAMES = ('left_hip_yaw', 'left_hip_roll', 'left_hip_pitch', 'left_knee', 'left_ankle',
               'neck_pitch', 'head_pitch', 'head_yaw', 'head_roll', 'mouth',
               'right_hip_yaw', 'right_hip_roll', 'right_hip_pitch', 'right_knee', 'right_ankle')
LABELS = ('左髋转向', '左髋侧摆', '左髋俯仰', '左膝', '左踝',
          '颈部俯仰', '头部俯仰', '头部转向', '头部侧摆', '鸭嘴',
          '右髋转向', '右髋侧摆', '右髋俯仰', '右膝', '右踝')
CATALOG = [dict(id=i, name=n, label=l) for i, n, l in zip(JOINT_IDS, JOINT_NAMES, LABELS)]
SERVO_FIELDS = ('sequence', 'segment', 'data_source', 'source_t_s', 'source_t_ns', 'received_at',
                'id', 'joint_name', 'position_rad', 'position_deg', 'target_rad', 'target_deg',
                'error_deg', 'velocity_rad_s', 'velocity_deg_s', 'current_ma', 'valid', 'error',
                'raw_position', 'raw_goal', 'raw_velocity', 'raw_current', 'device_status', 'raw_packet_hex')


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def values(params, key, required=False, partial=False):
    block = params.get(key)
    if block is None or block == []:
        if required:
            raise ValueError('状态未提供 15 个舵机的位置反馈')
        return [None] * 15
    if not isinstance(block, list) or len(block) != 15:
        raise ValueError(key + ' 应含 15 个数值')
    if not all(finite(v) or (partial and v is None) for v in block):
        raise ValueError(key + ' 含无效数值')
    return block[:]


def degrees(block):
    result = [math.degrees(v) if v is not None else None for v in block]
    if any(v is not None and not math.isfinite(v) for v in result):
        raise ValueError('舵机角度超出可转换范围')
    return result


def parse_servos(message):
    if not isinstance(message, dict) or message.get('method') not in ('robot.state', 'viewer.servos'):
        return None
    p = message.get('params')
    if not isinstance(p, dict):
        raise ValueError('舵机状态格式无效')
    # IMU-only direct messages do not contain servo measurements.
    if p.get('imu_source') == 'direct' and 'joints' not in p:
        return None
    if not finite(p.get('t')) or p['t'] < 0:
        raise ValueError('舵机状态缺少有效源时间戳')
    direct = p.get('servo_source') == 'direct'
    position = values(p, 'joints', required=True, partial=direct)
    target = values(p, 'targets', partial=direct)
    velocity = values(p, 'velocities', partial=direct)
    current = values(p, 'currents_ma', partial=direct)
    pos_deg, target_deg = degrees(position), degrees(target)
    error_deg = [a-b if a is not None and b is not None else None for a,b in zip(pos_deg, target_deg)]
    if any(v is not None and not math.isfinite(v) for v in error_deg):
        raise ValueError('舵机跟踪误差超出可转换范围')
    errors = p.get('servo_errors') if direct else None
    if not isinstance(errors, list) or len(errors) != 15:
        errors = [None if v is not None else '没有有效位置反馈' for v in position]
    raw = p.get('servo_raw') if direct else None
    if not isinstance(raw, list) or len(raw) != 15:
        raw = [None] * 15
    return dict(t=p['t'], t_ns=p.get('t_ns'), data_source='direct' if direct else 'robotd',
                position_rad=position, position_deg=pos_deg, target_rad=target, target_deg=target_deg,
                error_deg=error_deg,
                velocity_rad_s=velocity, velocity_deg_s=degrees(velocity), currents_ma=current,
                online=[v is not None for v in position], errors=errors, raw=raw,
                acquisition_ms=p.get('acquisition_ms') if finite(p.get('acquisition_ms')) else None)


class ServoCapture:
    def __init__(self, directory, mode, capacity, stale_seconds):
        self.path = directory / 'servos.csv'
        self.file = self.path.open('x', encoding='utf-8', newline='')
        self.writer = csv.writer(self.file)
        self.writer.writerow(SERVO_FIELDS)
        self.file.flush()
        self.mode, self.stale_seconds = mode, stale_seconds
        self.samples, self.rate = deque(maxlen=capacity), deque(maxlen=150)
        self.sequence = self.segment = self.invalid_count = 0
        self.last_t = self.last_received = self.latest = None
        self.status, self.detail, self.data_source = 'waiting', '等待舵机反馈', 'robotd'

    def set_status(self, status, detail):
        self.status, self.detail, self.latest = status, detail, None

    def begin_stream(self, source):
        self.segment += 1
        self.last_t = None
        self.rate.clear()
        self.data_source = source
        self.set_status('waiting', '等待舵机反馈')

    def ingest(self, message, wall, now):
        problem, sample = None, None
        try:
            sample = parse_servos(message)
            if sample is None:
                return False
            if self.last_t is not None and sample['t'] == self.last_t:
                raise ValueError('舵机源时间戳重复，等待新的反馈')
            if self.last_t is not None and sample['t'] < self.last_t:
                self.segment += 1
                self.rate.clear()
            self.last_t = sample['t']
            self.data_source = sample['data_source']
        except (ValueError, TypeError, OverflowError) as exc:
            problem = str(exc)
        stamp = datetime.fromtimestamp(wall, timezone.utc).isoformat()
        p = message.get('params', {}) if isinstance(message, dict) else {}
        p = p if isinstance(p, dict) else {}
        rows = []
        for i, joint in enumerate(CATALOG):
            valid = problem is None and sample['online'][i]
            raw = sample['raw'][i] if sample is not None else None
            raw = raw if isinstance(raw, dict) else {}
            get = lambda key: sample[key][i] if sample is not None and problem is None else None
            rows.append([self.sequence + 1 if problem is None else None, self.segment, self.data_source,
                         p.get('t') if finite(p.get('t')) else None, p.get('t_ns'), stamp,
                         joint['id'], joint['name'], get('position_rad'), get('position_deg'),
                         get('target_rad'), get('target_deg'), get('error_deg'), get('velocity_rad_s'),
                         get('velocity_deg_s'), get('currents_ma'), valid,
                         problem or (sample['errors'][i] if sample else ''),
                         raw.get('position'), raw.get('goal'), raw.get('velocity'),
                         raw.get('current'), raw.get('status'), raw.get('packet_hex')])
        self.writer.writerows(rows)
        self.file.flush()
        if problem or not any(sample['online']):
            self.invalid_count += 1
            self.set_status('invalid', problem or '15 个舵机均未返回有效反馈')
            return True
        self.sequence += 1
        sample.update(sequence=self.sequence, segment=self.segment, received_at=stamp)
        self.samples.append(sample)
        self.rate.append(sample['t'])
        self.latest, self.last_received = sample, now
        available = sum(sample['online'])
        self.status = 'replay' if self.mode == 'replay' else 'live'
        self.detail = ('历史舵机数据' if self.mode == 'replay' else
                       '舵机直读；robotd 未运行' if self.data_source == 'direct' else '正在接收 robotd 舵机反馈')
        self.detail += f' · {available}/15 路有效'
        return True

    def snapshot(self, after, now):
        age = None if self.last_received is None else max(0, now - self.last_received)
        status, detail = self.status, self.detail
        if status in ('live', 'replay') and age is not None and age > self.stale_seconds:
            status, detail = 'stale', '舵机反馈已超时，等待新数据'
        current = self.latest if status in ('live', 'replay') else None
        hz = None
        if current and len(self.rate) > 1 and self.rate[-1] > self.rate[0]:
            hz = (len(self.rate)-1) / (self.rate[-1]-self.rate[0])
            if not math.isfinite(hz): hz = None
        return dict(mode=self.mode, data_source=self.data_source, status=status, detail=detail,
                    catalog=CATALOG, latest=current, samples=[s for s in self.samples if s['sequence'] > after],
                    cursor=self.sequence, sample_count=self.sequence, invalid_count=self.invalid_count,
                    source_hz=hz, age_ms=age*1000 if age is not None else None,
                    skipped=max(0, self.samples[0]['sequence']-after-1) if self.samples else 0)

    def close(self):
        self.file.close()


def crc16(data):
    crc = 0
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x8005) & 0xffff if crc & 0x8000 else (crc << 1) & 0xffff
    return crc


def servo_read_packet(servo_id):
    if servo_id not in JOINT_IDS:
        raise ValueError('ID 不在本机的 15 个舵机中')
    packet = b'\xff\xff\xfd\x00' + bytes([servo_id]) + struct.pack('<H', 7) + b'\x02' + struct.pack('<HH', 116, 20)
    return packet + struct.pack('<H', crc16(packet))


class ServoPacketError(ValueError):
    def __init__(self, message, packet, status=None):
        super().__init__(message)
        self.raw = dict(packet_hex=packet.hex(), status=status)


def parse_servo_status(packet, servo_id):
    if len(packet) < 11 or packet[:4] != b'\xff\xff\xfd\x00' or packet[4] != servo_id:
        raise ServoPacketError('舵机状态头或 ID 不匹配', packet)
    if len(packet) != 7 + int.from_bytes(packet[5:7], 'little'):
        raise ServoPacketError('舵机状态长度错误', packet)
    if crc16(packet[:-2]) != int.from_bytes(packet[-2:], 'little'):
        raise ServoPacketError('舵机 CRC 错误', packet)
    body = packet[7:-2].replace(b'\xff\xff\xfd\xfd', b'\xff\xff\xfd')
    if len(body) < 2 or body[0] != 0x55:
        raise ServoPacketError('舵机状态格式错误', packet)
    if body[1] & 0x7f:
        raise ServoPacketError(f'舵机设备错误 0x{body[1]:02X}', packet, body[1])
    if len(body) != 22:
        raise ServoPacketError('舵机反馈长度错误', packet, body[1])
    # Alert bit is retained; it is not an instruction failure (same as robotd).
    return body[2:], body[1]


def decode_servo_block(data, status=0):
    if len(data) != 20:
        raise ValueError('舵机反馈应有 20 字节')
    goal, = struct.unpack_from('<i', data, 0)
    current, velocity, position = struct.unpack_from('<hii', data, 10)
    return dict(position_rad=2*math.pi*position/4096-math.pi,
                target_rad=2*math.pi*goal/4096-math.pi,
                velocity_rad_s=velocity*.229*2*math.pi/60, current_ma=abs(current),
                raw=dict(goal=goal, current=current, velocity=velocity, position=position, status=status))


class ServoReader:
    def __init__(self, fd, guard):
        self.fd, self.guard = fd, guard

    def read(self, servo_id):
        self.guard()
        packet = servo_read_packet(servo_id)
        import termios
        termios.tcflush(self.fd, termios.TCIFLUSH)
        self.guard()
        if os.write(self.fd, packet) != len(packet):
            raise OSError('串口 READ 请求发送不完整')
        end, buf = time.monotonic() + .02, b''
        while time.monotonic() < end:
            if not select.select([self.fd], [], [], max(0, end-time.monotonic()))[0]:
                continue
            try:
                buf += os.read(self.fd, 256)
            except BlockingIOError:
                continue
            while buf:
                start = buf.find(b'\xff\xff\xfd\x00')
                if start < 0:
                    buf = buf[-3:]
                    break
                buf = buf[start:]
                if len(buf) < 7:
                    break
                length = int.from_bytes(buf[5:7], 'little')
                if length > 64 or length < 4:
                    raise ServoPacketError('舵机状态长度异常', buf)
                if len(buf) < length+7:
                    break
                reply, buf = buf[:length+7], buf[length+7:]
                if reply == packet:
                    continue  # Some half-duplex adapters echo the READ request.
                data, status = parse_servo_status(reply, servo_id)
                result = decode_servo_block(data, status)
                result['raw']['packet_hex'] = reply.hex()
                return result
        raise ValueError('READ timeout')

    def snapshot(self):
        start = time.monotonic()
        positions, targets, velocities, currents, errors, raw = [], [], [], [], [], []
        for servo_id in JOINT_IDS:
            try:
                value = self.read(servo_id)
                error = None
            except ValueError as exc:
                value, error = dict(raw=getattr(exc, 'raw', None)), str(exc)
            positions.append(value.get('position_rad'))
            targets.append(value.get('target_rad'))
            velocities.append(value.get('velocity_rad_s'))
            currents.append(value.get('current_ma'))
            raw.append(value.get('raw'))
            errors.append(error)
        now = time.monotonic()
        return dict(method='viewer.servos', params=dict(t=now, t_ns=int(now*1e9), servo_source='direct',
                    joints=positions, targets=targets, velocities=velocities, currents_ma=currents,
                    servo_errors=errors, servo_raw=raw, acquisition_ms=(now-start)*1000))
