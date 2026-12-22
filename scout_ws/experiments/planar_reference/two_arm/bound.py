"""Exec continuation for a ticketed start only. Never call this file as a normal entry."""
import sys
import os
from admission import check,guard,driver,ticket,PROTOCOL
from deploy import HERE,V,ARMS,load,keep,folders,digest

if __name__=='__main__':
    assert __debug__ and len(sys.argv)==2 and sys.argv[1] in ARMS
    arm=sys.argv[1]
    before=load(ticket(arm,'before'))
    assert before['arm']==arm and before['binding']==digest(PROTOCOL)
    assert before['runtime']['owner']==guard.ptystatus()['owner']
    assert not any(os.path.lexists(k) for k in (*folders(arm),ticket(arm,'after'),ticket(arm,'driver_ok'),ticket(arm,'rejected')))
    check()
    import preflight
    assert preflight.__file__==str(HERE/'preflight.py')
    assert preflight.INSTALL==HERE.parents[2]/'evidence/garage/planar_reference_01/two_arm/install'
    assert before['runtime']['owner']==guard.ptystatus()['owner']
    sys.argv=[str(V/'study.py'),'--case','tunnel193','--arm',arm,'--label','pair01']
    exec(compile(driver(),'<planar_study>','exec'),{'__name__':'__main__','__file__':str(V/'study.py')})
    keep(ticket(arm,'driver_ok'),dict(arm=arm,binding=digest(PROTOCOL),pid=os.getpid(),
         validated=digest(folders(arm)[0]/'validated.json'),when=guard.now()))
