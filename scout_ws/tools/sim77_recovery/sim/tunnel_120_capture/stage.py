"""Render a study-only execute_path.py to an unused file. Never edit the running packages."""
import argparse
from hashlib import sha256
from pathlib import Path

HERE = Path(__file__).resolve().parent
BASE = '2cb33d8cdae48c2853ade24d07d4cdcca00842f5810604f9bd91ba8693a189ef'


def render(source):
    raw = source.read_bytes()
    if sha256(raw).hexdigest() != BASE:
        raise ValueError('review new executor source before creating a study')
    code = raw.decode()
    addon = (HERE/'budget.py').read_text()
    changes = [('        self.status_pub.publish(String(data=', '        self.log_execution(data)\n        self.status_pub.publish(String(data='),
               ('\ndef main():', '\n'+addon+'\n\ndef main():'),
               ('    node = Execution(session)', '    node = bounded(Execution, next_motion, planar, ns, rclpy)(session)')]
    for old,new in changes:
        if code.count(old) != 1:
            raise ValueError(old)
        code = code.replace(old,new)
    compile(code, 'execute_path.py', 'exec')
    return code.encode()


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('source', type=Path)
    p.add_argument('new_file', type=Path)
    args = p.parse_args()
    controller = render(args.source)
    with args.new_file.open('xb') as f:
        f.write(controller)
    args.new_file.chmod(0o755)
    print(sha256(controller).hexdigest())
