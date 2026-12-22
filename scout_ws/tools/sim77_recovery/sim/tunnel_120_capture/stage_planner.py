"""Generate instrumented planner sources only at two new paths owned by a study."""
from hashlib import sha256
from pathlib import Path
import argparse

HERE=Path(__file__).resolve().parent
BASE='5f6a3be153a70d3a4f14a07545d897bfc381593d434b88b019e0e6204227324e'


def render(source):
    data=source.read_bytes()
    if sha256(data).hexdigest()!=BASE:
        raise ValueError('review the planner source before adding the ordered study hooks')
    code=data.decode()
    changes=[
       ('import json\n','import json\nimport os\nfrom .trial_order import Journal, state\n'),
       ('        self.maps, self.odoms =', '''        if self.context.get_domain_id()!=77 or not self.sim or self.e.mode!='exploration':
            raise RuntimeError('requires local exploration simulation')
        self.log_order = Journal(os.environ['SCOUT_STUDY_JOURNAL'])
        self.maps, self.odoms ='''),
       ('            self.e.ingest(', '''            self.log_order.join(self.e, ns, grid, odom)
            self.e.ingest('''),
       ('    def execution(self, msg):\n        try:', '''    def execution(self, msg):
        before=state(self.e)
        try:'''),
       ('            self.e.feedback(event[','            accepted=self.e.feedback(event['),
       ('        except (ValueError, KeyError, TypeError, ImportError) as exc:', '''            self.log_order.execution(self.e,msg.data,before,accepted)
        except (ValueError, KeyError, TypeError, ImportError) as exc:
            self.log_order.execution(self.e,msg.data,before,None,str(exc))'''),
       ('    def goal(self, msg):\n        try:', '''    def goal(self, msg):
        self.log_order.append('unexpected_goal',ns=self.last)
        raise RuntimeError('external goal in a fixed autonomous study')

    def unused_manual_goal(self, msg):
        try:'''),
       ('    def reject(self, exc):\n', '''    def reject(self, exc):
        self.log_order.append('input_rejected',ns=self.last,why=str(exc),after=state(self.e))
'''),
       ('        roadmap, candidates =', '''        self.log_order.issued(e,row)
        roadmap, candidates ='''),
       ('        node.destroy_node()', '        node.log_order.close()\n        node.destroy_node()')]
    for old,new in changes:
        if code.count(old)!=1:
            raise ValueError('unexpected planner target '+old)
        code=code.replace(old,new)
    compile(code,'node.py','exec')
    return code.encode()


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('source',type=Path)
    p.add_argument('new_folder',type=Path)
    args=p.parse_args()
    for name,content in [('node.py',render(args.source)),('trial_order.py',(HERE/'trial_order.py').read_bytes())]:
        with (args.new_folder/name).open('xb') as out:
            out.write(content)
        print(name,sha256(content).hexdigest())
