"""Utilidades del protocolo PID (serie, multi-eje). Formato con J delante:
'J1 sp=50.0 ref=... pv=51.6 err=... [u=..] [raw=1234]' (u/raw opcionales)."""
import re

_S_RE = re.compile(
    r'(?:J(\d)\s+)?sp=([+-]?\d+\.?\d*).*?pv=([+-]?\d+\.?\d*).*?err=([+-]?\d+\.?\d*)(?:.*?raw=(\d+))?')


def parse_s(line):
    """Linea de estado -> dict(jid, sp, pv, err, raw) o None."""
    m = _S_RE.search(line)
    if not m:
        return None
    return {'jid': m.group(1),
            'sp': float(m.group(2)), 'pv': float(m.group(3)),
            'err': float(m.group(4)),
            'raw': int(m.group(5)) if m.group(5) is not None else None}


def clamp_pct(v):
    return max(0.0, min(100.0, float(v)))


def pct_to_raw(pct, raw0, raw100):
    return raw0 + (clamp_pct(pct) / 100.0) * (raw100 - raw0)


def raw_to_pct(raw, raw0, raw100):
    if raw100 == raw0:
        raise ValueError('rango raw nulo')
    return (raw - raw0) * 100.0 / (raw100 - raw0)


def pct_to_q(pct, q_at_0, q_at_100):
    if q_at_0 is None or q_at_100 is None:
        raise ValueError('eje sin calibrar en grados (q_at_0/q_at_100)')
    return q_at_0 + (clamp_pct(pct) / 100.0) * (q_at_100 - q_at_0)


def q_to_pct(q, q_at_0, q_at_100):
    if q_at_0 is None or q_at_100 is None:
        raise ValueError('eje sin calibrar en grados (q_at_0/q_at_100)')
    if q_at_100 == q_at_0:
        raise ValueError('rango angular nulo')
    return clamp_pct((q - q_at_0) * 100.0 / (q_at_100 - q_at_0))
