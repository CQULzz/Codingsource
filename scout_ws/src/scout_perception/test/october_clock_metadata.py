"""Look for independent evidence of the point clock in this recording, without choosing a correction."""
from argparse import ArgumentParser
from collections import Counter
from contextlib import closing
from pathlib import Path
import json
import sqlite3
import yaml

from rcl_interfaces.msg import Log, ParameterEvent
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.serialization import deserialize_message

from october_input import BAG, DB, META, digest, require

TERMS=('rslidar','robosense','helios','time_stamp','stamp_first_point','timestamp_mode',
       'use_sensor_clock','time_offset_ns','point_time','point timestamp','lidar_driver')


def contains(s):
    return [x for x in TERMS if x in s.lower()]


def audit():
    info=BAG/'metadata.yaml'
    require(digest(info)==META,'wrong metadata')
    meta=yaml.safe_load(info.read_text())['rosbag2_bagfile_information']
    names=[row['topic_metadata']['name'] for row in meta['topics_with_message_count']]
    related=[k for k in names if contains(k) or any(t in k for t in ('/lidar/','/clock','/parameter_events'))]
    db,=BAG.glob('*.db3')
    counts=Counter()
    matches=Counter()
    with closing(sqlite3.connect(db.resolve().as_uri()+'?mode=ro&immutable=1',uri=True)) as c:
        for topic,data in c.execute("""SELECT topics.name,messages.data FROM messages JOIN topics
            ON topics.id=messages.topic_id WHERE topics.name IN ('/parameter_events','/rosout',
            '/diagnostics','/diagnostics_graph/unknowns') ORDER BY messages.timestamp,messages.id"""):
            counts[topic]+=1
            if topic=='/parameter_events':
                msg=deserialize_message(data,ParameterEvent)
                for p in [*msg.new_parameters,*msg.changed_parameters,*msg.deleted_parameters]:
                    for term in contains(msg.node+' '+p.name):
                        matches[topic,msg.node,term]+=1
            elif topic=='/rosout':
                msg=deserialize_message(data,Log)
                for term in contains(msg.name+' '+msg.msg):
                    matches[topic,msg.name,term]+=1
            else:
                msg=deserialize_message(data,DiagnosticArray)
                for row in msg.status:
                    for term in contains(' '.join([row.name,row.hardware_id,row.message]+
                                                  [v.key+' '+v.value for v in row.values])):
                        matches[topic,row.name,term]+=1
    return dict(metadata_sha256=META,db_from_bound_input=DB,metadata_keys=list(meta),topics=related,
                parameter_events=counts['/parameter_events'],counts=counts,searched=TERMS,
                matches=[[*key,v] for key,v in sorted(matches.items())])


if __name__=='__main__':
    parser=ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    result=audit()
    with args.output.open('x') as f:
        json.dump(result,f,allow_nan=False,indent=2)
    print(result['counts'],len(result['matches']),result['matches'][:12])
