import json
import math
from pathlib import Path
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy


def qos():
    return QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.VOLATILE)


def default_model_dir():
    for parent in Path(__file__).resolve().parents:
        if (parent/'balance_env.py').exists():return str(parent)
    return ''


def encode(packet):
    return json.dumps(packet,allow_nan=False)


def decode(text):
    value=json.loads(text)
    if not isinstance(value,dict):raise ValueError('Packet must be a JSON object.')
    return value


def valid_command(packet,run_id,seq,mode):
    value=packet.get('value')
    return (packet.get('schema')==1 and packet.get('run_id')==run_id and type(packet.get('seq')) is int
            and packet['seq']==seq and packet.get('mode')==mode
            and type(value) in (int,float) and math.isfinite(value))
