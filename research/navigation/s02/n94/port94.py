"""N94/1 D. Field-only projections, never a registration or permission."""
from hashlib import sha256
from json import dumps

T=100_000_000
SCHEMA='N94/1'

def require(test,why):
    if not test:
        raise ValueError(why)

def digest(obj):
    return sha256(dumps(obj,allow_nan=False,sort_keys=True,separators=(',',':')).encode()).hexdigest()

def clock(start,deadline,nominal):
    require(all(type(v) is int for v in (start,deadline,nominal)) and
            0<=start<=deadline and nominal>=0 and (deadline-start)%T==0,'invalid clock')
    paid=(nominal+T-1)//T*T
    return dict(nominal_ns=nominal,whole_ns=paid,full_due=start+paid<=deadline,
                first_due=bool(paid and start+T<=deadline),independent=paid>T)

def for_t80(book):
    from .catalog94 import checked
    report=checked(book)
    require(report['complete'] and report['frozen'] is not None,'incomplete scope')
    return report['frozen']

def for_i101(book):
    from .catalog94 import checked
    report=checked(book)
    return dict(schema=SCHEMA,scope=report['scope'],complete=report['complete'],
                ledger=report['ledger'],routes=report['routes'],enumeration_sha=report['enumeration_sha'],
                registered=False,authorized=False,issued=False)
